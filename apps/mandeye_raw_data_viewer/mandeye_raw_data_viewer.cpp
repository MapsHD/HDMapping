#include <imgui.h>
#include <imgui_internal.h>
#include <implot/implot.h>
#include <rlImGui.h>

#ifdef _WIN32
// windows.h (pulled in transitively by the headers below) declares CloseWindow/ShowCursor like raylib.h does.
#define CloseWindow CloseWindow_win32
#define ShowCursor ShowCursor_win32
#endif

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <spdlog/spdlog.h>

#include <Core/export_laz.h>
#include <Core/hash_utils.h>
#include <Core/imu_rest_detection.h>
#include <Core/pfd_wrapper.hpp>
#include <Core/raylib_utils.hpp>
#include <Core/transformations.h>

#include <RaylibWidgets/PlatformKeys.h>
#include <RaylibWidgets/Timeline.h>

#include <Eigen/Eigen>

#include "../lidar_odometry_step_1/lidar_odometry.h"
#include "../lidar_odometry_step_1/lidar_odometry_utils.h"
#include "recording_source_factory.h"
#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string_view>

#include <HDMapping/HDMAPPING_ConfigureInfo.hpp>

#include "tbb/tbb.h"
#include <mutex>

#include <opencv2/opencv.hpp>

#ifdef _WIN32
#undef CloseWindow
#undef ShowCursor
#include "resource.h"
#endif

///////////////////////////////////////////////////////////////////////////////////

std::string winTitle = std::string("Raw data viewer ") + HDMAPPING_CONFIGURE_PROJECT_VERSION;

std::vector<std::string> infoLines = { "This program is optional step in MANDEYE process",
                                       "",
                                       "It analyzes LiDAR data created by Mission Recorder",
                                       "Next step will be to load data with 'lidar_odometry_step_1' app" };

// App specific shortcuts (using empty dummy until needed)
std::vector<ShortcutEntry> appShortcuts(80, { "", "", "" });

#define SAMPLE_PERIOD (1.0 / 200.0)
namespace fs = std::filesystem;

ImVec4 pc_color = ImVec4(1.0f, 0.0f, 0.0f, 1.00f);
ImVec4 pc_color2 = ImVec4(0.0f, 0.0f, 1.0f, 1.00f);

struct AllData
{
    std::vector<std::pair<double, double>> timestamps;
    std::vector<Eigen::Affine3d> poses;
    std::vector<Point3Di> points_local;
    std::vector<int> lidar_ids;
};
std::vector<AllData> all_data;

struct ImuData
{
    std::vector<double> timestampLidar;
    std::vector<double> timestampRel; // timestampLidar shifted so the dataset starts at 0 [s]
    double datasetStart = 0.0; // absolute timestamp of the first IMU sample [s]
    std::vector<double> angX;
    std::vector<double> angY;
    std::vector<double> angZ;
    std::vector<double> accX;
    std::vector<double> accY;
    std::vector<double> accZ;
    std::vector<double> yaw;
    std::vector<double> pitch;
    std::vector<double> roll;
};
ImuData imu_data_plot;

//! Loaded points per second of each LiDAR, in 1 s bins on the same relative time axis as the IMU plots.
struct PointRateData
{
    std::vector<double> binStartRel; //!< start of each bin, relative to ImuData::datasetStart [s]
    std::map<int, std::vector<double>> countsPerLidar; //!< lidar id -> points in each bin
    int decimation = 1; //!< every Nth point was loaded, so counts are 1/N of the recorded rate
};
PointRateData point_rate_plot;

//! Counts the points of every LiDAR in 1 s bins starting at t0 (absolute LiDAR time [s]).
PointRateData compute_point_rate(const std::vector<std::vector<Point3Di>>& points_per_file, double t0, int decimation)
{
    PointRateData out;
    out.decimation = decimation;
    std::map<int, std::map<int64_t, double>> sparse;
    int64_t first_bin = std::numeric_limits<int64_t>::max();
    int64_t last_bin = std::numeric_limits<int64_t>::lowest();
    for (const auto& file : points_per_file)
        for (const auto& p : file)
        {
            const int64_t bin = static_cast<int64_t>(std::floor(p.timestamp - t0));
            sparse[p.lidarid][bin] += 1.0;
            first_bin = std::min(first_bin, bin);
            last_bin = std::max(last_bin, bin);
        }
    if (sparse.empty())
        return out;
    // dense bins, so a LiDAR that drops out shows as zero instead of a line bridging the gap
    const size_t n = static_cast<size_t>(last_bin - first_bin + 1);
    out.binStartRel.resize(n);
    for (size_t i = 0; i < n; i++)
        out.binStartRel[i] = static_cast<double>(first_bin + static_cast<int64_t>(i));
    for (const auto& [lidar_id, bins] : sparse)
    {
        auto& counts = out.countsPerLidar[lidar_id];
        counts.assign(n, 0.0);
        for (const auto& [bin, count] : bins)
            counts[static_cast<size_t>(bin - first_bin)] = count;
    }
    return out;
}

std::vector<std::string> laz_files;
//! Time span of every LAZ and IMU file load_data read, drawn as lanes under the playback timeline.
InputFileSpans file_spans;
//! [start, end] LiDAR-clock times [s] of the stretches VQF detected the IMU at rest.
std::vector<std::pair<double, double>> motionless_segments;
bool show_file_lanes = true;
std::vector<std::string> photos_files;
std::map<uint64_t, std::string> photo_files_ts;

double filter_threshold_xy_inner = 0.0; // no filtering for raw viewing
double filter_threshold_xy_outer = 300.0; // no filtering for raw viewing
bool skip_first_file = true; // as step 1: the first LAZ file's points are dropped
int load_decimation = 1; //!< read only every Nth point of each file on load; 1 keeps all
bool fusionConventionNwu = true;
bool fusionConventionEnu = false;
bool fusionConventionNed = false;
int number_of_points_threshold = 20000;
bool is_init = false;
int index_rendered_points_local = -1;

// Playback bar (bottom of the window). The playhead is a time in seconds since the
// first chunk's start; index_rendered_points_local follows it while playing/scrubbing.
double playhead_sec = 0.0;
bool playback_playing = false;
float playback_speed = 1.0f;
int playhead_index = -1; //!< chunk the playhead last matched; another index means it was picked elsewhere
// std::vector<std::vector<Point3Di>> all_points_local;
// std::vector<std::vector<Point3Di>> all_points_local;
// std::vector<std::vector<int>> all_lidar_ids;
std::vector<int> indexes_to_filename;

// cached inputs to the chunking pass below, kept around so number_of_points_threshold
// can be changed and re-applied (rebuildAllData) without reloading files from disk
std::vector<std::vector<Point3Di>> g_points_per_file;
std::vector<std::pair<double, double>> g_timestamps_cache;
std::vector<Eigen::Affine3d> g_poses_cache;
double vqf_tauAcc = 0.5;
double wx = 1000000.0;
double wy = 1000000.0;
double wz = 1000000.0;
double wom = 1000000.0;
double wfi = 1000000.0;
double wka = 1000000.0;
// bool is_slerp = false;

double distance_bucket = 0.5;
double polar_angle_deg = 5;
double azimutal_angle_deg = 5;
double max_distance_lidar = 70.0;
int robust_and_accurate_lidar_odometry_iterations = 20;
bool useMultithread = true;

std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> rgd_nn;
std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> mean_cov;
bool show_mean_cov = false;
bool show_rgd_nn = false;
bool show_imu_data = false;
bool show_cameras_data = true;
bool is_settings_gui = false;
bool color_by_intensity = false;
bool intensity_shading = true;
float intensity_gamma = 1.0f;

namespace photos
{
    cv::Mat imgToShow;
    std::string imgToShowFn;
    unsigned int photo_texture_cam0 = 0;
    double nearestTs = 0;
    int photo_width_cam0 = 0;
    int photo_height_cam0 = 0;
} // namespace photos

///////////////////////////////////////////////////////////////////////////////////

static ImVec2 DisplayImageFit(ImTextureID tex, int tex_w, int tex_h, bool allow_upscale = true)
{
    ImVec2 avail = ImGui::GetContentRegionAvail();
    if (tex_w <= 0 || tex_h <= 0 || avail.x <= 0.0f || avail.y <= 0.0f)
        return ImVec2(0, 0);

    float sx = avail.x / float(tex_w);
    float sy = avail.y / float(tex_h);
    float scale = std::min(sx, sy);
    if (!allow_upscale)
        scale = std::min(scale, 1.0f);

    ImVec2 disp(scale * tex_w, scale * tex_h);

    ImVec2 cur = ImGui::GetCursorPos();
    ImGui::SetCursorPosX(cur.x + (avail.x - disp.x) * 0.5f); // center horizontally
    ImGui::Image(tex, disp);
    // cursor Y is already advanced by Image; no restore needed

    return disp;
}

void render_nearest_photo(double ts)
{
    using namespace photos;
    // find closest photo
    if (photo_files_ts.empty())
    {
        return;
    }
    uint64_t ts_uint64 = static_cast<uint64_t>(ts * 1e9);
    auto it = photo_files_ts.lower_bound(ts_uint64);
    if (it == photo_files_ts.end())
    {
        return;
    }
    const std::string& photo_file = it->second;
    if (photo_file == imgToShowFn)
    {
        return;
    }
    spdlog::info("render_nearest_photo: {}", photo_file);
    cv::Mat img = cv::imread(photo_file);
    if (img.empty())
    {
        return;
    }
    cv::Mat img_rgb;
    cv::cvtColor(img, img_rgb, cv::COLOR_BGR2RGB);
    imgToShow = img_rgb;
    imgToShowFn = photo_file;
    photos::nearestTs = double(it->first) / 1e9;
    // upload to OpenGL texture (rlLoadTexture() sets linear filtering and 1-byte unpack alignment for RGB)
    photo_width_cam0 = imgToShow.cols;
    photo_height_cam0 = imgToShow.rows;
    if (photo_texture_cam0 != 0)
        rlUnloadTexture(photo_texture_cam0);
    photo_texture_cam0 = rlLoadTexture(imgToShow.data, photo_width_cam0, photo_height_cam0, PIXELFORMAT_UNCOMPRESSED_R8G8B8, 1);
}

void optimize()
{
#if 0
    rgd_nn.clear();

    // NDT::GridParameters rgd_params_sc;

    // rgd_params_sc.resolution_X = distance_bucket;
    // rgd_params_sc.resolution_Y = polar_angle_deg;
    // rgd_params_sc.resolution_Z = azimutal_angle_deg;

    if (index_rendered_points_local >= 0 && index_rendered_points_local < all_data.size())
    {
        // std::vector<Point3Di> points_local_sf;
        std::vector<Point3Di> points_local;
        auto tr = all_data[index_rendered_points_local].poses;
        auto trmm = all_data[index_rendered_points_local].poses;

        for (size_t i = 0; i < all_data[index_rendered_points_local].points_local.size(); i++)
        {
            auto lower = std::lower_bound(all_data[index_rendered_points_local].timestamps.begin(), all_data[index_rendered_points_local].timestamps.end(), all_data[index_rendered_points_local].points_local[i].timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                { return lhs.first < rhs; });

            int index_pose = std::distance(all_data[index_rendered_points_local].timestamps.begin(), lower) - 1;

            if (index_pose >= 0 && index_pose < all_data[index_rendered_points_local].poses.size())
            {
                // Eigen::Affine3d m = all_data[index_rendered_points_local].poses[index_pose];
                // Eigen::Vector3d p = m * all_data[index_rendered_points_local].points_local[i].point;
                double r_l = all_data[index_rendered_points_local].points_local[i].point.norm();
                if (r_l > 0.5 && all_data[index_rendered_points_local].points_local[i].index_pose != -1 && r_l < max_distance_lidar)
                {
                    // double polar_angle_deg_l = atan2(all_data[index_rendered_points_local].points_local[i].point.y(), all_data[index_rendered_points_local].points_local[i].point.x()) / M_PI * 180.0;
                    // double azimutal_angle_deg_l = acos(all_data[index_rendered_points_local].points_local[i].point.z() / r_l) / M_PI * 180.0;
                    all_data[index_rendered_points_local].points_local[i].index_pose = index_pose;
                    points_local.push_back(all_data[index_rendered_points_local].points_local[i]);

                    ///////////////////////////////////////////////////////
                    // Point3Di p_sl = all_data[index_rendered_points_local].points_local[i];
                    // p_sl.point.x() = r_l;
                    // p_sl.point.y() = polar_angle_deg_l;
                    // p_sl.point.z() = azimutal_angle_deg_l;

                    // points_local_sf.push_back(p_sl);
                }
            }
        }

        //spdlog::info("points_local.size(): {}", points_local.size());
        // points_local
        // points_local_sf

        std::vector<Point3Di>
            point_cloud_global;
        std::vector<Eigen::Vector3d> point_cloud_global_sc;

        for (size_t i = 0; i < points_local.size(); i++)
        {
            Point3Di pg = points_local[i];
            pg.point = tr[points_local[i].index_pose] * pg.point;
            point_cloud_global.push_back(pg);
            double r_g = pg.point.norm();
            point_cloud_global_sc.emplace_back(r_g, atan2(pg.point.y(), pg.point.x()) / M_PI * 180.0, acos(pg.point.z() / r_g) / M_PI * 180.0);
        }

        NDT::GridParameters rgd_params_sc;

        rgd_params_sc.resolution_X = distance_bucket;
        rgd_params_sc.resolution_Y = polar_angle_deg;
        rgd_params_sc.resolution_Z = azimutal_angle_deg;
        Eigen::Vector3d b(rgd_params_sc.resolution_X, rgd_params_sc.resolution_Y, rgd_params_sc.resolution_Z);

        NDTBucketMapType buckets;
        update_rgd_spherical_coordinates(rgd_params_sc, buckets, point_cloud_global, point_cloud_global_sc, false);
        //update_rgd(rgd_params_sc, buckets, point_cloud_global, {0, 0, 0});

        std::vector<Eigen::Triplet<double>> tripletListA;
        std::vector<Eigen::Triplet<double>> tripletListP;
        std::vector<Eigen::Triplet<double>> tripletListB;

        for (size_t i = 0; i < point_cloud_global.size(); i++)
        {

            auto index_of_bucket = get_rgd_index_3d(point_cloud_global_sc[i], b);
            //auto index_of_bucket = get_rgd_index_3d(point_cloud_global[i].point, b);
            auto bucket_it = buckets.find(index_of_bucket);
            // no bucket found
            if (bucket_it == buckets.end())
            {
                continue;
            }
            auto& this_bucket = bucket_it->second;

            rgd_nn.emplace_back(point_cloud_global[i].point, this_bucket.mean);

            const Eigen::Matrix3d& infm = this_bucket.cov.inverse();
            const double threshold = 100000.0;

            if ((infm.array() > threshold).any())
            {
                continue;
            }
            if ((infm.array() < -threshold).any())
            {
                continue;
            }

            const Eigen::Affine3d& m_pose = tr[points_local[i].index_pose];
            //spdlog::info("points_local[i].index_pose {}", points_local[i].index_pose);
            const Eigen::Vector3d& p_s = points_local[i].point;
            const TaitBryanPose pose_s = pose_tait_bryan_from_affine_matrix(m_pose);
            double delta_x;
            double delta_y;
            double delta_z;

            ////
            Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;
            // TaitBryanPose pose_s = pose_tait_bryan_from_affine_matrix((*mposes)[p.index_pose]);

            point_to_point_source_to_target_tait_bryan_wc(delta_x, delta_y, delta_z,
                pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka,
                p_s.x(), p_s.y(), p_s.z(), this_bucket.mean.x(), this_bucket.mean.y(), this_bucket.mean.z());

            // spdlog::info("delta_x: {}", delta_x);
            // spdlog::info("delta_y: {}", delta_y);
            // spdlog::info("delta_z: {}", delta_z);

            if (sqrt(delta_x * delta_x + delta_y * delta_y + delta_z * delta_z) < 0.001)
            {
                continue;
            }

            point_to_point_source_to_target_tait_bryan_wc_jacobian(jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

            int c = points_local[i].index_pose * 6;

            // std::mutex &m = my_mutex[0]; // mutexes[intermediate_points_i.index_pose];
            // std::unique_lock lck(m);
            int ir = tripletListB.size();

            for (int row = 0; row < 3; row++)
            {
                for (int col = 0; col < 6; col++)
                {
                    if (jacobian(row, col) != 0.0)
                    {
                        tripletListA.emplace_back(ir + row, c + col, -jacobian(row, col));
                    }
                }
            }
            tripletListB.emplace_back(ir, 0, delta_x);
            tripletListB.emplace_back(ir + 1, 0, delta_y);
            tripletListB.emplace_back(ir + 2, 0, delta_z);

            tripletListP.emplace_back(ir, ir, infm(0, 0));
            tripletListP.emplace_back(ir, ir + 1, infm(0, 1));
            tripletListP.emplace_back(ir, ir + 2, infm(0, 2));
            tripletListP.emplace_back(ir + 1, ir, infm(1, 0));
            tripletListP.emplace_back(ir + 1, ir + 1, infm(1, 1));
            tripletListP.emplace_back(ir + 1, ir + 2, infm(1, 2));
            tripletListP.emplace_back(ir + 2, ir, infm(2, 0));
            tripletListP.emplace_back(ir + 2, ir + 1, infm(2, 1));
            tripletListP.emplace_back(ir + 2, ir + 2, infm(2, 2));

            ///
        }

        std::vector<std::pair<int, int>> odo_edges;
        for (size_t i = 1; i < tr.size(); i++)
        {
            odo_edges.emplace_back(i - 1, i);
        }

        std::vector<TaitBryanPose> poses;
        std::vector<TaitBryanPose> poses_desired;

        for (size_t i = 0; i < tr.size(); i++)
        {
            poses.push_back(pose_tait_bryan_from_affine_matrix(tr[i]));
        }
        for (size_t i = 0; i < trmm.size(); i++)
        {
            poses_desired.push_back(pose_tait_bryan_from_affine_matrix(trmm[i]));
        }

        for (size_t i = 0; i < odo_edges.size(); i++)
        {
            Eigen::Matrix<double, 6, 1> relative_pose_measurement_odo;
            relative_pose_tait_bryan_wc_case1(relative_pose_measurement_odo,
                poses_desired[odo_edges[i].first].px,
                poses_desired[odo_edges[i].first].py,
                poses_desired[odo_edges[i].first].pz,
                poses_desired[odo_edges[i].first].om,
                poses_desired[odo_edges[i].first].fi,
                poses_desired[odo_edges[i].first].ka,
                poses_desired[odo_edges[i].second].px,
                poses_desired[odo_edges[i].second].py,
                poses_desired[odo_edges[i].second].pz,
                poses_desired[odo_edges[i].second].om,
                poses_desired[odo_edges[i].second].fi,
                poses_desired[odo_edges[i].second].ka);

            Eigen::Matrix<double, 6, 1> delta;
            relative_pose_obs_eq_tait_bryan_wc_case1(
                delta,
                poses[odo_edges[i].first].px,
                poses[odo_edges[i].first].py,
                poses[odo_edges[i].first].pz,
                poses[odo_edges[i].first].om,
                poses[odo_edges[i].first].fi,
                poses[odo_edges[i].first].ka,
                poses[odo_edges[i].second].px,
                poses[odo_edges[i].second].py,
                poses[odo_edges[i].second].pz,
                poses[odo_edges[i].second].om,
                poses[odo_edges[i].second].fi,
                poses[odo_edges[i].second].ka,
                relative_pose_measurement_odo(0, 0),
                relative_pose_measurement_odo(1, 0),
                relative_pose_measurement_odo(2, 0),
                relative_pose_measurement_odo(3, 0),
                relative_pose_measurement_odo(4, 0),
                relative_pose_measurement_odo(5, 0));

            Eigen::Matrix<double, 6, 12, Eigen::RowMajor> jacobian;
            relative_pose_obs_eq_tait_bryan_wc_case1_jacobian(jacobian,
                poses[odo_edges[i].first].px,
                poses[odo_edges[i].first].py,
                poses[odo_edges[i].first].pz,
                poses[odo_edges[i].first].om,
                poses[odo_edges[i].first].fi,
                poses[odo_edges[i].first].ka,
                poses[odo_edges[i].second].px,
                poses[odo_edges[i].second].py,
                poses[odo_edges[i].second].pz,
                poses[odo_edges[i].second].om,
                poses[odo_edges[i].second].fi,
                poses[odo_edges[i].second].ka);

            int ir = tripletListB.size();

            int ic_1 = odo_edges[i].first * 6;
            int ic_2 = odo_edges[i].second * 6;

            for (size_t row = 0; row < 6; row++)
            {
                tripletListA.emplace_back(ir + row, ic_1, -jacobian(row, 0));
                tripletListA.emplace_back(ir + row, ic_1 + 1, -jacobian(row, 1));
                tripletListA.emplace_back(ir + row, ic_1 + 2, -jacobian(row, 2));
                tripletListA.emplace_back(ir + row, ic_1 + 3, -jacobian(row, 3));
                tripletListA.emplace_back(ir + row, ic_1 + 4, -jacobian(row, 4));
                tripletListA.emplace_back(ir + row, ic_1 + 5, -jacobian(row, 5));

                tripletListA.emplace_back(ir + row, ic_2, -jacobian(row, 6));
                tripletListA.emplace_back(ir + row, ic_2 + 1, -jacobian(row, 7));
                tripletListA.emplace_back(ir + row, ic_2 + 2, -jacobian(row, 8));
                tripletListA.emplace_back(ir + row, ic_2 + 3, -jacobian(row, 9));
                tripletListA.emplace_back(ir + row, ic_2 + 4, -jacobian(row, 10));
                tripletListA.emplace_back(ir + row, ic_2 + 5, -jacobian(row, 11));
            }

            tripletListB.emplace_back(ir, 0, delta(0, 0));
            tripletListB.emplace_back(ir + 1, 0, delta(1, 0));
            tripletListB.emplace_back(ir + 2, 0, delta(2, 0));
            tripletListB.emplace_back(ir + 3, 0, delta(3, 0));
            tripletListB.emplace_back(ir + 4, 0, delta(4, 0));
            tripletListB.emplace_back(ir + 5, 0, delta(5, 0));

            tripletListP.emplace_back(ir, ir, wx);
            tripletListP.emplace_back(ir + 1, ir + 1, wy);
            tripletListP.emplace_back(ir + 2, ir + 2, wz);
            tripletListP.emplace_back(ir + 3, ir + 3, wom);
            tripletListP.emplace_back(ir + 4, ir + 4, wfi);
            tripletListP.emplace_back(ir + 5, ir + 5, wka);
        }

        int ic = 0;
        int ir = tripletListB.size();
        tripletListA.emplace_back(ir, ic * 6 + 0, 1);
        tripletListA.emplace_back(ir + 1, ic * 6 + 1, 1);
        tripletListA.emplace_back(ir + 2, ic * 6 + 2, 1);
        tripletListA.emplace_back(ir + 3, ic * 6 + 3, 1);
        tripletListA.emplace_back(ir + 4, ic * 6 + 4, 1);
        tripletListA.emplace_back(ir + 5, ic * 6 + 5, 1);

        /*tripletListP.emplace_back(ir, ir, 1000000);
        tripletListP.emplace_back(ir + 1, ir + 1, 1000000);
        tripletListP.emplace_back(ir + 2, ir + 2, 1000000);
        tripletListP.emplace_back(ir + 3, ir + 3, 1000000);
        tripletListP.emplace_back(ir + 4, ir + 4, 1000000);
        tripletListP.emplace_back(ir + 5, ir + 5, 1000000);*/
        tripletListP.emplace_back(ir, ir, 1);
        tripletListP.emplace_back(ir + 1, ir + 1, 1);
        tripletListP.emplace_back(ir + 2, ir + 2, 1);
        tripletListP.emplace_back(ir + 3, ir + 3, 1);
        tripletListP.emplace_back(ir + 4, ir + 4, 1);
        tripletListP.emplace_back(ir + 5, ir + 5, 1);

        tripletListB.emplace_back(ir, 0, 0);
        tripletListB.emplace_back(ir + 1, 0, 0);
        tripletListB.emplace_back(ir + 2, 0, 0);
        tripletListB.emplace_back(ir + 3, 0, 0);
        tripletListB.emplace_back(ir + 4, 0, 0);
        tripletListB.emplace_back(ir + 5, 0, 0);

        Eigen::SparseMatrix<double> matA(tripletListB.size(), tr.size() * 6);
        Eigen::SparseMatrix<double> matP(tripletListB.size(), tripletListB.size());
        Eigen::SparseMatrix<double> matB(tripletListB.size(), 1);

        matA.setFromTriplets(tripletListA.begin(), tripletListA.end());
        matP.setFromTriplets(tripletListP.begin(), tripletListP.end());
        matB.setFromTriplets(tripletListB.begin(), tripletListB.end());

        Eigen::SparseMatrix<double> AtPA(tr.size() * 6, tr.size() * 6);
        Eigen::SparseMatrix<double> AtPB(tr.size() * 6, 1);

        {
            Eigen::SparseMatrix<double> AtP = matA.transpose() * matP;
            AtPA = (AtP)*matA;
            AtPB = (AtP)*matB;
        }

        tripletListA.clear();
        tripletListP.clear();
        tripletListB.clear();

        // AtPA += AtPAndt.sparseView();
        // AtPB += AtPBndt.sparseView();

        // Eigen::SparseMatrix<double> AtPA_I(tr.size() * 6, tr.size() * 6);
        // AtPA_I.setIdentity();
        // AtPA += AtPA_I;

        Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>>
            solver(AtPA);
        Eigen::SparseMatrix<double> x = solver.solve(AtPB);
        std::vector<double> h_x;
        for (int k = 0; k < x.outerSize(); ++k)
        {
            for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
            {
                h_x.push_back(it.value());

                std::cout << it.value() << " ";
            }
        }

        if (h_x.size() == 6 * tr.size())
        {
            int counter = 0;

            for (size_t i = 0; i < tr.size(); i++)
            {
                TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(tr[i]);
                auto prev_pose = pose;
                pose.px += h_x[counter++];
                pose.py += h_x[counter++];
                pose.pz += h_x[counter++];
                pose.om += h_x[counter++];
                pose.fi += h_x[counter++];
                pose.ka += h_x[counter++];

                // Eigen::Vector3d p1(prev_pose.px, prev_pose.py, prev_pose.pz);
                // Eigen::Vector3d p2(pose.px, pose.py, pose.pz);

                // if ((p1 - p2).norm() < 1.0)
                //{
                tr[i] = affine_matrix_from_pose_tait_bryan(pose);
                //}
            }
            all_data[index_rendered_points_local].poses = tr;
        }
    }
#endif

    NDT::GridParameters rgd_params_sc;

    rgd_params_sc.resolution_X = distance_bucket;
    rgd_params_sc.resolution_Y = polar_angle_deg;
    rgd_params_sc.resolution_Z = azimutal_angle_deg;

    if (index_rendered_points_local >= 0 && index_rendered_points_local < all_data.size())
    {
        std::vector<Eigen::Affine3d> tr = all_data[index_rendered_points_local].poses; // = worker_data[i].intermediate_trajectory;
        std::vector<Eigen::Affine3d> trmm =
            all_data[index_rendered_points_local].poses; // = worker_data[i].intermediate_trajectory_motion_model;

        std::vector<Point3Di> points_local_sf;
        std::vector<Point3Di> points_local;

        for (size_t i = 0; i < all_data[index_rendered_points_local].points_local.size(); i++)
        {
            auto lower = std::lower_bound(
                all_data[index_rendered_points_local].timestamps.begin(),
                all_data[index_rendered_points_local].timestamps.end(),
                all_data[index_rendered_points_local].points_local[i].timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                {
                    return lhs.first < rhs;
                });

            int index_pose = std::distance(all_data[index_rendered_points_local].timestamps.begin(), lower) - 1;

            if (index_pose >= 0 && index_pose < all_data[index_rendered_points_local].poses.size())
            {
                all_data[index_rendered_points_local].points_local[i].index_pose = index_pose;
                // Eigen::Affine3d m = all_data[index_rendered_points_local].poses[index_pose];
                // Eigen::Vector3d p = m * all_data[index_rendered_points_local].points_local[i].point;
                double r_l = all_data[index_rendered_points_local].points_local[i].point.norm();
                if (r_l > 0.5 && all_data[index_rendered_points_local].points_local[i].index_pose != -1 && r_l < max_distance_lidar)
                {
                    double polar_angle_deg_l = atan2(
                                                   all_data[index_rendered_points_local].points_local[i].point.y(),
                                                   all_data[index_rendered_points_local].points_local[i].point.x()) /
                        M_PI * 180.0;
                    double azimutal_angle_deg_l =
                        acos(all_data[index_rendered_points_local].points_local[i].point.z() / r_l) / M_PI * 180.0;

                    points_local.push_back(all_data[index_rendered_points_local].points_local[i]);

                    ///////////////////////////////////////////////////////
                    Point3Di p_sl = all_data[index_rendered_points_local].points_local[i];
                    p_sl.point.x() = r_l;
                    p_sl.point.y() = polar_angle_deg_l;
                    p_sl.point.z() = azimutal_angle_deg_l;

                    points_local_sf.push_back(p_sl);
                }
            }
        }

        spdlog::info("optimize_sf2");
        for (int iter = 0; iter < robust_and_accurate_lidar_odometry_iterations; iter++)
        {
            optimize_sf2(points_local, points_local_sf, tr, trmm, rgd_params_sc, useMultithread, wx, wy, wz, wom, wfi, wka);
            trmm = tr;
        }

        all_data[index_rendered_points_local].poses = tr;
    }

    return;
}

std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> get_nn()
{
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> nn;
    if (index_rendered_points_local >= 0 && index_rendered_points_local < all_data.size())
    {
        // for (size_t i = 0; i < all_data[index_rendered_points_local].poses.size(); i++){
        //     all_data[index_rendered_points_local].poses[i](0, 3) += 1.0;
        // }

        auto worker_data = all_data[index_rendered_points_local];

        // index data
        for (size_t i = 0; i < worker_data.points_local.size(); i++)
        {
            auto lower = std::lower_bound(
                worker_data.timestamps.begin(),
                worker_data.timestamps.end(),
                worker_data.points_local[i].timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                {
                    return lhs.first < rhs;
                });

            int index_pose = std::distance(worker_data.timestamps.begin(), lower) - 1;

            if (index_pose >= 0 && index_pose < worker_data.poses.size())
            {
                worker_data.points_local[i].index_pose = index_pose;
            }
            else
            {
                worker_data.points_local[i].index_pose = -1;
            }
        }

        NDT::GridParameters rgd_params;
        // rgd_params.resolution_X = 0.3; // distance bucket
        // rgd_params.resolution_Y = 0.3; // polar angle deg
        // rgd_params.resolution_Z = 0.3; // azimutal angle deg

        rgd_params.resolution_X = distance_bucket; // distance bucket
        rgd_params.resolution_Y = polar_angle_deg; // polar angle deg
        rgd_params.resolution_Z = azimutal_angle_deg; // azimutal angle deg

        std::vector<Point3Di> point_cloud_global;
        std::vector<Point3Di> points_local;

        std::vector<Eigen::Vector3d> point_cloud_global_sc;
        std::vector<Point3Di> points_local_sc;

        for (size_t i = 0; i < worker_data.points_local.size(); i++)
        {
            double r_l = worker_data.points_local[i].point.norm();
            if (r_l > 0.5 && worker_data.points_local[i].index_pose != -1 && r_l < max_distance_lidar)
            {
                double polar_angle_deg_l =
                    atan2(worker_data.points_local[i].point.y(), worker_data.points_local[i].point.x()) / M_PI * 180.0;
                double azimutal_angle_deg_l = acos(worker_data.points_local[i].point.z() / r_l) / M_PI * 180.0;

                Eigen::Vector3d pp = worker_data.points_local[i].point;
                // pps.x() = r;
                // pps.y() = polar_angle_deg;
                // pps.z() = azimutal_angle_deg;
                // point_cloud_spherical_coordinates.push_back(pps);

                Eigen::Affine3d pose = worker_data.poses[worker_data.points_local[i].index_pose];

                pp = pose * pp;

                Point3Di pg = worker_data.points_local[i];
                pg.point = pp;

                point_cloud_global.push_back(pg);
                points_local.push_back(worker_data.points_local[i]);

                ///////////////////////////////////////////////////////
                Point3Di p_sl = worker_data.points_local[i];
                p_sl.point.x() = r_l;
                p_sl.point.y() = polar_angle_deg_l;
                p_sl.point.z() = azimutal_angle_deg_l;

                points_local_sc.push_back(p_sl);
                //
                double r_g = pg.point.norm();
                double polar_angle_deg_g = atan2(pg.point.y(), pg.point.x()) / M_PI * 180.0;
                double azimutal_angle_deg_g = acos(pg.point.z() / r_l) / M_PI * 180.0;

                Eigen::Vector3d p_sg = worker_data.points_local[i].point;
                p_sg.x() = r_g;
                p_sg.y() = polar_angle_deg_g;
                p_sg.z() = azimutal_angle_deg_g;

                point_cloud_global_sc.push_back(p_sg);
            }
        }

        NDTBucketMapType buckets;
        update_rgd_spherical_coordinates(rgd_params, buckets, point_cloud_global, point_cloud_global_sc);

        /////////////
        // std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> nn;
        Eigen::Vector3d b(rgd_params.resolution_X, rgd_params.resolution_Y, rgd_params.resolution_Z);

        for (size_t i = 0; i < point_cloud_global_sc.size(); i++)
        {
            auto index_of_bucket = get_rgd_index_3d(point_cloud_global_sc[i], b);

            auto bucket_it = buckets.find(index_of_bucket);

            if (bucket_it != buckets.end())
            {
                auto& this_bucket = bucket_it->second;
                this_bucket.number_of_points++;
                // const auto &curr_mean = points_global[i].point;
                const auto& mean = this_bucket.mean;

                nn.emplace_back(point_cloud_global[i].point, mean);

                //////////////
            }
        }
    }
    return nn;
}

std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> get_mean_cov()
{
    std::vector<std::pair<Eigen::Vector3d, Eigen::Matrix3d>> mc;
    if (index_rendered_points_local >= 0 && index_rendered_points_local < all_data.size())
    {
        // for (size_t i = 0; i < all_data[index_rendered_points_local].poses.size(); i++){
        //     all_data[index_rendered_points_local].poses[i](0, 3) += 1.0;
        // }

        auto worker_data = all_data[index_rendered_points_local];

        // index data
        for (size_t i = 0; i < worker_data.points_local.size(); i++)
        {
            auto lower = std::lower_bound(
                worker_data.timestamps.begin(),
                worker_data.timestamps.end(),
                worker_data.points_local[i].timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                {
                    return lhs.first < rhs;
                });

            int index_pose = std::distance(worker_data.timestamps.begin(), lower) - 1;

            if (index_pose >= 0 && index_pose < worker_data.poses.size())
                worker_data.points_local[i].index_pose = index_pose;
            else
                worker_data.points_local[i].index_pose = -1;
        }

        NDT::GridParameters rgd_params;
        // rgd_params.resolution_X = 0.3; // distance bucket
        // rgd_params.resolution_Y = 0.3; // polar angle deg
        // rgd_params.resolution_Z = 0.3; // azimutal angle deg

        rgd_params.resolution_X = distance_bucket; // distance bucket
        rgd_params.resolution_Y = polar_angle_deg; // polar angle deg
        rgd_params.resolution_Z = azimutal_angle_deg; // azimutal angle deg

        std::vector<Point3Di> point_cloud_global;
        std::vector<Point3Di> points_local;

        std::vector<Eigen::Vector3d> point_cloud_global_sc;
        std::vector<Point3Di> points_local_sc;

        for (size_t i = 0; i < worker_data.points_local.size(); i++)
        {
            double r_l = worker_data.points_local[i].point.norm();
            if (r_l > 0.5 && worker_data.points_local[i].index_pose != -1 && r_l < max_distance_lidar)
            {
                double polar_angle_deg_l =
                    atan2(worker_data.points_local[i].point.y(), worker_data.points_local[i].point.x()) / M_PI * 180.0;
                double azimutal_angle_deg_l = acos(worker_data.points_local[i].point.z() / r_l) / M_PI * 180.0;

                Eigen::Vector3d pp = worker_data.points_local[i].point;
                // pps.x() = r;
                // pps.y() = polar_angle_deg;
                // pps.z() = azimutal_angle_deg;
                // point_cloud_spherical_coordinates.push_back(pps);

                Eigen::Affine3d pose = worker_data.poses[worker_data.points_local[i].index_pose];

                pp = pose * pp;

                Point3Di pg = worker_data.points_local[i];
                pg.point = pp;

                point_cloud_global.push_back(pg);
                points_local.push_back(worker_data.points_local[i]);

                ///////////////////////////////////////////////////////
                Point3Di p_sl = worker_data.points_local[i];
                p_sl.point.x() = r_l;
                p_sl.point.y() = polar_angle_deg_l;
                p_sl.point.z() = azimutal_angle_deg_l;

                points_local_sc.push_back(p_sl);
                //
                double r_g = pg.point.norm();
                double polar_angle_deg_g = atan2(pg.point.y(), pg.point.x()) / M_PI * 180.0;
                double azimutal_angle_deg_g = acos(pg.point.z() / r_l) / M_PI * 180.0;

                Eigen::Vector3d p_sg = worker_data.points_local[i].point;
                p_sg.x() = r_g;
                p_sg.y() = polar_angle_deg_g;
                p_sg.z() = azimutal_angle_deg_g;

                point_cloud_global_sc.push_back(p_sg);
            }
        }

        NDTBucketMapType buckets;
        update_rgd_spherical_coordinates(rgd_params, buckets, point_cloud_global, point_cloud_global_sc);

        /////////////
        Eigen::Vector3d b(rgd_params.resolution_X, rgd_params.resolution_Y, rgd_params.resolution_Z);

        for (const auto& b : buckets)
        {
            auto& this_bucket = b.second;

            mc.emplace_back(this_bucket.mean, this_bucket.cov);
        }
    }

    return mc;
}

// Re-chunks the already-loaded points (g_points_per_file / g_timestamps_cache / g_poses_cache)
// into all_data using the current number_of_points_threshold. Smaller thresholds mean each
// Index step in the playback bar covers less time, giving finer time navigation.
void rebuildAllData(bool preserve_position)
{
    double preserved_time = 0.0;
    bool have_preserved_time = false;
    if (preserve_position && index_rendered_points_local >= 0 && index_rendered_points_local < static_cast<int>(all_data.size()) &&
        !all_data[index_rendered_points_local].timestamps.empty())
    {
        preserved_time = all_data[index_rendered_points_local].timestamps.front().first;
        have_preserved_time = true;
    }

    all_data.clear();
    all_data.shrink_to_fit();
    indexes_to_filename.clear();
    indexes_to_filename.shrink_to_fit();

    if (number_of_points_threshold < 1)
        number_of_points_threshold = 1;

    const auto& pointsPerFile = g_points_per_file;
    const auto& timestamps = g_timestamps_cache;
    const auto& poses = g_poses_cache;

    int number_of_points = 0;
    for (const auto& pp : pointsPerFile)
        number_of_points += static_cast<int>(pp.size());

    spdlog::info("Number of points: {}", number_of_points);
    spdlog::info("Start indexing points");

    std::vector<Point3Di> points_local;
    std::vector<int> lidar_ids;

    for (size_t i = 0; i < pointsPerFile.size(); i++)
    {
        std::cout << "Indexed file " << i + 1 << "/" << pointsPerFile.size() << "\r";

        for (const auto& pp : pointsPerFile[i])
        {
            auto lower = std::lower_bound(
                timestamps.begin(),
                timestamps.end(),
                pp.timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                {
                    return lhs.first < rhs;
                });

            int index_pose = static_cast<int>(std::distance(timestamps.begin(), lower)) - 1;

            if (index_pose >= 0 && index_pose < static_cast<int>(poses.size()))
            {
                points_local.push_back(pp);
                lidar_ids.push_back(pp.lidarid);
            }

            if (points_local.size() > static_cast<size_t>(number_of_points_threshold))
            {
                indexes_to_filename.push_back(static_cast<int>(i));

                AllData data;
                data.points_local = points_local;
                data.lidar_ids = lidar_ids;

                for (size_t k = 0; k < timestamps.size(); k++)
                {
                    if (timestamps[k].first >= points_local[0].timestamp &&
                        timestamps[k].first <= points_local[points_local.size() - 1].timestamp)
                    {
                        data.timestamps.push_back(timestamps[k]);
                        data.poses.push_back(poses[k]);
                    }
                }

                // correct points timestamps
                if (data.timestamps.size() > 2)
                {
                    double ts_begin = data.timestamps[0].first;
                    double ts_step =
                        (data.timestamps[data.timestamps.size() - 1].first - data.timestamps[0].first) / data.points_local.size();

                    for (size_t pp_i = 0; pp_i < data.points_local.size(); pp_i++)
                        data.points_local[pp_i].timestamp = ts_begin + pp_i * ts_step;
                }

                all_data.push_back(data);

                points_local.clear();
                lidar_ids.clear();
            }
        }
    }

    spdlog::info("Indexing points finished\n");

    if (all_data.size() > 0)
    {
        is_init = true;
        index_rendered_points_local = 0;

        if (have_preserved_time)
        {
            for (size_t i = 0; i < all_data.size(); i++)
            {
                if (!all_data[i].timestamps.empty() && preserved_time >= all_data[i].timestamps.front().first &&
                    preserved_time <= all_data[i].timestamps.back().first)
                {
                    index_rendered_points_local = static_cast<int>(i);
                    break;
                }
            }
        }
    }
    else
    {
        is_init = false;
        index_rendered_points_local = -1;
    }

    // re-anchor the playhead on the (re)selected chunk; a new dataset starts paused
    playhead_index = -1;
    if (!preserve_position)
        playback_playing = false;
}

//! Loads the files of a Mandeye data folder, or the prepared recording when source is set (input_file_names is then
//! empty).
std::string load_warning; //!< why a recording failed to load or shows nothing; shown until dismissed

//! @return Why the loaded recording shows nothing, or empty when it shows something.
//! @note The viewer places points along the IMU trajectory, so it needs IMU samples spanning the points' time.
std::string empty_view_warning(const Imu& imu_data)
{
    if (!all_data.empty())
        return {};
    size_t points = 0;
    double first = std::numeric_limits<double>::max();
    double last = std::numeric_limits<double>::lowest();
    for (const auto& file : g_points_per_file)
    {
        if (file.empty())
            continue;
        points += file.size();
        first = std::min(first, file.front().timestamp);
        last = std::max(last, file.back().timestamp);
    }
    std::ostringstream out;
    if (points == 0)
        out << "The recording has no points.";
    else if (imu_data.empty())
        out << "The recording has no IMU samples, so its " << points << " points cannot be shown:\n"
            << "the viewer places them along the IMU trajectory.";
    else
    {
        const double imu_first = std::get<0>(imu_data.front()).first;
        const double imu_last = std::get<0>(imu_data.back()).first;
        if (last >= imu_first && first <= imu_last)
            return {};
        out << std::fixed << std::setprecision(3) << "No point falls within the IMU time span, so nothing can be shown\n"
            << "(are the LiDAR and the IMU on different clocks?).\n"
            << "IMU:    " << imu_first << " .. " << imu_last << " s\n"
            << "points: " << first << " .. " << last << " s";
    }
    return out.str();
}

void loadFiles(std::vector<std::string> input_file_names, const std::shared_ptr<RecordingSource>& source = nullptr)
{
    LidarOdometryParams params; // dummy for load_data function
    params.save_calibration_validation = false;
    params.lazy_load_raw_clouds = false; // the viewer shows every cloud
    params.filter_threshold_xy_inner = filter_threshold_xy_inner;
    params.filter_threshold_xy_outer = filter_threshold_xy_outer;
    params.skip_first_file = skip_first_file;

    std::vector<std::vector<Point3Di>> pointsPerFile;
    Imu imu_data;

    // no files selected, quit loading
    if (input_file_names.empty() && !source)
        return;

    if (source)
        source->setKeepEvery(static_cast<size_t>(std::max(1, load_decimation)));
    InputFileSpans spans;
    const bool loaded = source ? load_data(source, params, pointsPerFile, imu_data, spans)
                               : load_data(input_file_names, params, pointsPerFile, imu_data, false, spans);
    if (loaded)
    {
        file_spans = std::move(spans);
        // clear possible previous data

        all_data.clear();
        all_data.shrink_to_fit();

        imu_data_plot.timestampLidar.clear();
        imu_data_plot.timestampRel.clear();
        imu_data_plot.datasetStart = 0.0;
        imu_data_plot.angX.clear();
        imu_data_plot.angY.clear();
        imu_data_plot.angZ.clear();
        imu_data_plot.accX.clear();
        imu_data_plot.accY.clear();
        imu_data_plot.accZ.clear();
        imu_data_plot.yaw.clear();
        imu_data_plot.pitch.clear();
        imu_data_plot.roll.clear();

        imu_data_plot.timestampLidar.shrink_to_fit();
        imu_data_plot.timestampRel.shrink_to_fit();
        imu_data_plot.angX.shrink_to_fit();
        imu_data_plot.angY.shrink_to_fit();
        imu_data_plot.angZ.shrink_to_fit();
        imu_data_plot.accX.shrink_to_fit();
        imu_data_plot.accY.shrink_to_fit();
        imu_data_plot.accZ.shrink_to_fit();
        imu_data_plot.yaw.shrink_to_fit();
        imu_data_plot.pitch.shrink_to_fit();
        imu_data_plot.roll.shrink_to_fit();

        photo_files_ts.clear();

        laz_files.clear();

        // specific processing for RAW data viewer

        std::sort(input_file_names.begin(), input_file_names.end());
        for (const auto& fileName : input_file_names)
        {
            std::string ext = fs::path(fileName).extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

            if ((ext == ".laz" || ext == ".las") && !source)
                laz_files.push_back(fileName);
            else if (ext == ".jpg" || ext == ".jpeg")
            {
                photos_files.push_back(fileName);
                // decode filename e.g.: ` cam0_1761264773592270949.jpg`
                const std::string filename = fs::path(fileName).stem().string();
                std::string cam_id = filename.substr(0, filename.find("_"));
                std::string timestamp = filename.substr(filename.find("_") + 1, filename.size());

                spdlog::info("cam_id: {}", cam_id);
                spdlog::info("timestamp: {}", timestamp);
                spdlog::info("filename: {}", filename);

                if (cam_id == "cam0" && !timestamp.empty())
                {
                    try
                    {
                        uint64_t ts = std::stoull(timestamp);
                        photo_files_ts[ts] = fileName;
                    } catch (const std::exception& e)
                    {
                        spdlog::error("Error parsing timestamp from filename: {} - {}", filename, e.what());
                    }
                }
            }
        }

        // a recording's chunks have no files of their own: name them as load_data did
        if (source)
            for (const auto& span : file_spans.laz)
                laz_files.push_back(span.file);

        // rest of RAW data viewer processing

        // VQF initialization
        double avg_dt = SAMPLE_PERIOD;
        if (imu_data.size() >= 2)
        {
            const double t0 = std::get<0>(imu_data.front()).first;
            const double t1 = std::get<0>(imu_data.back()).first;
            const double duration = t1 - t0;

            if (t1 > t0)
                avg_dt = duration / static_cast<double>(imu_data.size() - 1);

            if (duration > 24 * 60 * 60)
            {
                spdlog::error("Session is absurdly long : start time : {}, end time {}", t0, t1);
                spdlog::error("Setting rate to {}", SAMPLE_PERIOD);
                avg_dt = SAMPLE_PERIOD;
            }
        }

        ImuRestDetector::Params rest_params;
        rest_params.tau_acc = vqf_tauAcc > 0.0 ? vqf_tauAcc : 3.0;
        rest_params.averaging_period = SAMPLE_PERIOD;
        // produce warning
        if (std::fabs(avg_dt - SAMPLE_PERIOD) > 0.01)
        {
            spdlog::warn("The dt found is strange : {}", avg_dt);
        }
        spdlog::info("avg_dt: {}", avg_dt);
        // VQF orientation and the motionless segments: runs of samples VQF flags as rest
        ImuRestDetector rest_detector(rest_params, avg_dt);
        if (rest_detector.window() > 1)
            spdlog::info("VQF input averaged over {} samples", rest_detector.window());

        std::map<double, std::pair<Eigen::Matrix4d, double>> trajectory;

        int counter = 1;

        for (size_t i = 0; i < imu_data.size(); i++)
        {
            const auto& [timestamp_pair, gyr, acc] = imu_data[i];

            rest_detector.update(timestamp_pair.first, gyr.cast<double>(), acc.cast<double>());

            const Eigen::Quaterniond d = rest_detector.orientation();
            Eigen::Affine3d t{ Eigen::Matrix4d::Identity() };
            t.rotate(d);

            trajectory[timestamp_pair.first] = std::pair(t.matrix(), timestamp_pair.second);

            Eigen::Vector3d euler = d.toRotationMatrix().eulerAngles(0, 1, 2) * (180.0 / M_PI);
            counter++;
            if (counter % 100 == 0)
            {
                spdlog::info("[{} of {}]: Roll {}, Pitch {}, Yaw {}", counter, imu_data.size(), euler.x(), euler.y(), euler.z());
            }

            // log it for implot
            imu_data_plot.timestampLidar.push_back(timestamp_pair.first);
            imu_data_plot.angX.push_back(gyr.x());
            imu_data_plot.angY.push_back(gyr.y());
            imu_data_plot.angZ.push_back(gyr.z());
            imu_data_plot.accX.push_back(acc.x());
            imu_data_plot.accY.push_back(acc.y());
            imu_data_plot.accZ.push_back(acc.z());
            imu_data_plot.yaw.push_back(euler.z());
            imu_data_plot.pitch.push_back(euler.y());
            imu_data_plot.roll.push_back(euler.x());
        }

        motionless_segments = rest_detector.finish();
        spdlog::info("{} motionless segment(s) detected", motionless_segments.size());

        // timeline x-axis is shown relative to the first IMU sample so it starts at 0 [s];
        // datasetStart keeps the absolute value for reference / annotations
        if (!imu_data_plot.timestampLidar.empty())
        {
            imu_data_plot.datasetStart = imu_data_plot.timestampLidar.front();
            imu_data_plot.timestampRel.reserve(imu_data_plot.timestampLidar.size());
            for (double ts : imu_data_plot.timestampLidar)
                imu_data_plot.timestampRel.push_back(ts - imu_data_plot.datasetStart);
        }

        std::vector<std::pair<double, double>> timestamps;
        std::vector<Eigen::Affine3d> poses;
        for (const auto& t : trajectory)
        {
            timestamps.emplace_back(t.first, t.second.second);
            Eigen::Affine3d m;
            m.matrix() = t.second.first;
            poses.push_back(m);
        }

        point_rate_plot = compute_point_rate(pointsPerFile, imu_data_plot.datasetStart, std::max(1, load_decimation));

        g_points_per_file = std::move(pointsPerFile);
        g_timestamps_cache = std::move(timestamps);
        g_poses_cache = std::move(poses);

        rebuildAllData(false);

        load_warning = empty_view_warning(imu_data);
        if (!load_warning.empty())
            spdlog::warn("{}", load_warning);
    }
    else
    {
        const auto errors = params.run_report->errors();
        load_warning = errors.empty() ? "Could not load recording." : errors.back();
        if (!all_data.empty())
            load_warning += "\nThe previous recording is still displayed.";
    }
}

//! Appends the files of a Mandeye data folder (and its CAMERA_0 photos) to input_file_names.
void collectFolderFiles(const std::string& input_folder_name, std::vector<std::string>& input_file_names)
{
    const std::vector<std::filesystem::path> subDirs{ "", "CAMERA_0" };
    for (const auto& subdir : subDirs)
    {
        const auto location = std::filesystem::path(input_folder_name) / subdir;
        if (fs::exists(location))
        {
            for (const auto& entry : fs::directory_iterator(location))
                if (entry.is_regular_file())
                    input_file_names.push_back(entry.path().string());
        }
    }
}

std::unique_ptr<RecordingSourceConfigUi> source_config_ui; //!< the open options window of a recording kind, if any
std::vector<std::string> source_config_files; //!< the picked files and folder contents, for photos, once the window opens
std::string source_open_error;

//! Opens paths (files and folders) through the recording kind that reads them, in its options window when it has one.
//! Photos among the paths, or in the folders and their CAMERA_0, are shown with the recording.
void openRecording(const std::vector<std::string>& paths)
{
    if (paths.empty())
        return;
    const std::vector<fs::path> recording_paths(paths.begin(), paths.end());
    const auto kind = RecordingSourceFactory::find(recording_paths);
    if (!kind)
    {
        spdlog::error("No recording kind reads '{}'", paths.front());
        return;
    }
    spdlog::info("Opening '{}' as {}", paths.front(), kind->name());

    // a single file stands for its whole folder, as the kinds open it
    std::vector<std::string> files;
    if (paths.size() == 1 && fs::is_regular_file(paths.front()))
        collectFolderFiles(fs::path(paths.front()).parent_path().string(), files);
    for (const auto& path : paths)
    {
        if (fs::is_directory(path))
            collectFolderFiles(path, files);
        else if (paths.size() > 1)
            files.push_back(path);
    }

    if (auto ui = kind->configure(recording_paths))
    {
        source_open_error.clear();
        source_config_ui = std::move(ui);
        source_config_files = std::move(files);
        return;
    }
    std::string error;
    const auto source = kind->open(recording_paths, error);
    if (!source)
    {
        spdlog::error("Cannot read '{}' as {}: {}", paths.front(), kind->name(), error);
        return;
    }
    loadFiles(files, source);
}

void openFolder()
{
    const std::string input_folder_name = mandeye::fd::SelectFolder("Select Mandeye data folder");
    spdlog::info("Selected folder: '{}'", input_folder_name);
    if (!input_folder_name.empty())
        openRecording({ input_folder_name });
}

void openFiles()
{
    openRecording(mandeye::fd::OpenFileDialog("Load all files", RecordingSourceFactory::fileFilters(), true));
}

//! Options window of the recording kind being opened; Open loads the recording.
void source_config_window()
{
    bool open = true;
    ImGui::Begin(source_config_ui->title().c_str(), &open, ImGuiWindowFlags_AlwaysAutoResize);
    if (source_config_ui->draw())
    {
        const auto source = source_config_ui->open(source_open_error);
        if (source)
        {
            loadFiles(source_config_files, source);
            open = false;
        }
    }
    if (!source_open_error.empty())
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s", source_open_error.c_str());
    ImGui::End();
    if (!open)
        source_config_ui.reset();
}

//! The load warning, centred until closed.
void load_warning_window()
{
    bool open = true;
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::Begin(all_data.empty() ? "Nothing to show" : "Recording not loaded", &open, ImGuiWindowFlags_AlwaysAutoResize);
    ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s", load_warning.c_str());
    ImGui::End();
    if (!open)
        load_warning.clear();
}

void imu_data_gui()
{
    ImGui::Begin("IMU data", &show_imu_data);
    {
        if (imu_data_plot.timestampRel.size() > 0)
        {
            // All timelines below use time relative to the start of the dataset (t = 0 s).
            // t0 is that start expressed as an absolute LiDAR timestamp in seconds.
            const double t0 = imu_data_plot.datasetStart;

            ImGui::TextDisabled("Time axis is relative to dataset start.");
            ImGui::Text("Dataset start (t = 0 s) = %.6f s absolute LiDAR time", t0);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Add this offset to any x-axis value to get the absolute LiDAR timestamp [s]");
            ImGui::Text("Dataset duration: %.3f s", imu_data_plot.timestampRel.back());
            ImGui::Separator();

            static double x_min = 0.0;
            static double x_max = 20.0;

            // currently rendered point block, expressed on the relative time axis
            double annotation = 0;
            bool has_annotation = false;
            if (index_rendered_points_local >= 0 && index_rendered_points_local < all_data.size())
            {
                if (all_data[index_rendered_points_local].timestamps.size() > 0)
                {
                    annotation = all_data[index_rendered_points_local].timestamps.front().first - t0;
                    has_annotation = true;
                }
            }

            const double* ts = imu_data_plot.timestampRel.data();
            const int ts_n = (int)imu_data_plot.timestampRel.size();

            if (ImPlot::BeginPlot("IMU - acceleration 'm/s^2", ImVec2(-1, 0)))
            {
                ImPlot::SetupAxisLimits(ImAxis_X1, x_min, x_max, ImGuiCond_Once);
                ImPlot::SetupAxisLinks(ImAxis_X1, &x_min, &x_max);
                ImPlot::SetupAxis(ImAxis_X1, "time since dataset start [s]");
                ImPlot::PlotLine("accX", ts, imu_data_plot.accX.data(), ts_n);
                ImPlot::PlotLine("accY", ts, imu_data_plot.accY.data(), ts_n);
                ImPlot::PlotLine("accZ", ts, imu_data_plot.accZ.data(), ts_n);
                if (has_annotation)
                    ImPlot::TagX(annotation, ImVec4(1, 0, 0, 1));
                ImPlot::EndPlot();
            }

            if (ImPlot::BeginPlot("Imu - gyro", ImVec2(-1, 0)))
            {
                ImPlot::SetupAxisLimits(ImAxis_X1, x_min, x_max, ImGuiCond_Once);
                ImPlot::SetupAxisLinks(ImAxis_X1, &x_min, &x_max);
                ImPlot::SetupAxis(ImAxis_X1, "time since dataset start [s]");
                ImPlot::PlotLine("angX", ts, imu_data_plot.angX.data(), ts_n);
                ImPlot::PlotLine("angY", ts, imu_data_plot.angY.data(), ts_n);
                ImPlot::PlotLine("angZ", ts, imu_data_plot.angZ.data(), ts_n);
                if (has_annotation)
                    ImPlot::TagX(annotation, ImVec4(1, 0, 0, 1));
                ImPlot::EndPlot();
            }

            if (ImPlot::BeginPlot("IMU - AHRS angles [deg]", ImVec2(-1, 0)))
            {
                ImPlot::SetupAxisLimits(ImAxis_X1, x_min, x_max, ImGuiCond_Once);
                ImPlot::SetupAxisLinks(ImAxis_X1, &x_min, &x_max);
                ImPlot::SetupAxis(ImAxis_X1, "time since dataset start [s]");
                ImPlot::PlotLine("yaw", ts, imu_data_plot.yaw.data(), ts_n);
                ImPlot::PlotLine("pitch", ts, imu_data_plot.pitch.data(), ts_n);
                ImPlot::PlotLine("roll", ts, imu_data_plot.roll.data(), ts_n);
                if (has_annotation)
                    ImPlot::TagX(annotation, ImVec4(1, 0, 0, 1));
                ImPlot::EndPlot();
            }

            if (!point_rate_plot.binStartRel.empty() && ImPlot::BeginPlot("LiDAR - points per second", ImVec2(-1, 0)))
            {
                ImPlot::SetupAxisLimits(ImAxis_X1, x_min, x_max, ImGuiCond_Once);
                ImPlot::SetupAxisLinks(ImAxis_X1, &x_min, &x_max);
                ImPlot::SetupAxis(ImAxis_X1, "time since dataset start [s]");
                const std::string y_label = point_rate_plot.decimation > 1
                    ? "loaded points/s (every " + std::to_string(point_rate_plot.decimation) + "th)"
                    : "points/s";
                ImPlot::SetupAxis(ImAxis_Y1, y_label.c_str(), ImPlotAxisFlags_AutoFit);
                for (const auto& [lidar_id, counts] : point_rate_plot.countsPerLidar)
                {
                    const std::string name = "lidar " + std::to_string(lidar_id);
                    ImPlot::PlotStairs(name.c_str(), point_rate_plot.binStartRel.data(), counts.data(), static_cast<int>(counts.size()));
                }
                if (has_annotation)
                    ImPlot::TagX(annotation, ImVec4(1, 0, 0, 1));
                ImPlot::EndPlot();
            }

            if (!photo_files_ts.empty() && ImPlot::BeginPlot("Photos"))
            {
                ImPlot::SetupAxisLimits(ImAxis_X1, x_min, x_max, ImGuiCond_Once);
                ImPlot::SetupAxisLinks(ImAxis_X1, &x_min, &x_max);
                ImPlot::SetupAxis(ImAxis_X1, "time since dataset start [s]");
                // plot photos timestamps, also relative to the dataset start
                std::vector<double> photo_timestamps;
                std::vector<double> dummy;
                for (const auto& [ts_ns, fn] : photo_files_ts)
                {
                    photo_timestamps.push_back(static_cast<double>(ts_ns) / 1e9 - t0);
                    dummy.push_back(0.0);
                }
                ImPlot::PlotScatter("photos", photo_timestamps.data(), dummy.data(), (int)photo_timestamps.size());
                if (has_annotation)
                    ImPlot::TagX(annotation, ImVec4(1, 0, 0, 1));
                ImPlot::EndPlot();
            }
        }

        if (ImGui::Button("Save 'ts gyr_x gyr_y gyr_z acc_x acc_y acc_z yaw_rad pitch_rad roll_rad' to csv"))
        {
            std::string output_file_name = "";
            output_file_name = mandeye::fd::SaveFileDialog("Save IMU data", {}, "");
            spdlog::info("file to save: '{}'", output_file_name);

            ofstream file;
            file.open(output_file_name);
            file << std::setprecision(20);
            for (size_t i = 0; i < imu_data_plot.timestampLidar.size(); i++)
            {
                file << imu_data_plot.timestampLidar[i] << " " << imu_data_plot.angX[i] << " " << imu_data_plot.angY[i] << " "
                     << imu_data_plot.angZ[i] << " " << imu_data_plot.accX[i] << " " << imu_data_plot.accY[i] << " "
                     << imu_data_plot.accZ[i] << " " << imu_data_plot.yaw[i] << " " << imu_data_plot.pitch[i] << " "
                     << imu_data_plot.roll[i] << std::endl;
            }

            file.close();
        }
    }

    ImGui::End();
}

void settings_gui()
{
    if (ImGui::Begin("Settings", &is_settings_gui))
    {
        ImGui::PushItemWidth(ImGuiNumberWidth);
        ImGui::InputInt("number_of_points_threshold", &number_of_points_threshold);
        if (number_of_points_threshold < 1)
            number_of_points_threshold = 1;
        if (ImGui::IsItemHovered())
        {
            ImGui::BeginTooltip();
            ImGui::Text("Max number of points per rendered chunk (one 'Index' step).");
            ImGui::Text("Lower = shorter time span per chunk = finer time navigation in the playback bar.");
            ImGui::EndTooltip();
        }
        ImGui::BeginDisabled(!is_init);
        ImGui::SameLine();
        if (ImGui::Button("Rebin"))
            rebuildAllData(true);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Re-chunk the already loaded data with the new threshold, keeping the current time position");
        ImGui::EndDisabled();
        if (is_init)
            ImGui::Text("Chunks: %d", static_cast<int>(all_data.size()));

        ImGui::InputDouble("VQF tauAcc [s]", &vqf_tauAcc);
        if (ImGui::IsItemHovered())
        {
            ImGui::BeginTooltip();
            ImGui::Text("VQF accelerometer time constant (tauAcc) in seconds.");
            ImGui::Text("Controls how strongly accelerometer corrects the gyroscope-based orientation.");
            ImGui::Text("Higher = more gyro trust (stable but may drift). Lower = more acc trust (noisy but no drift).");
            ImGui::EndTooltip();
        }

        // ImGui::Checkbox("is_slerp", &is_slerp);

        ImGui::PopItemWidth();

        ImGui::BeginDisabled(!is_init);
        if (ImGui::Button("Save point cloud"))
        {
            std::string output_file_name = "";
            output_file_name = mandeye::fd::SaveFileDialog("Save las or laz file", mandeye::fd::LAS_LAZ_filter);

            if (output_file_name.size() > 0)
            {
                spdlog::info("las or laz file to save: '{}'", output_file_name);

                std::vector<Eigen::Vector3d> pointcloud;
                std::vector<unsigned short> intensity;
                std::vector<double> timestamps;

                /*if (index_rendered_points_local >= 0 && index_rendered_points_local < all_points_local.size())
                {
                    for (size_t i = 0; i < all_points_local[index_rendered_points_local].size(); i++)
                    {
                        pointcloud.emplace_back(all_points_local[index_rendered_points_local][i].point.x(),
                all_points_local[index_rendered_points_local][i].point.y(), all_points_local[index_rendered_points_local][i].point.z());
                        intensity.push_back(all_points_local[index_rendered_points_local][i].intensity);
                        timestamps.push_back(all_points_local[index_rendered_points_local][i].timestamp);
                    }
                }*/

                if (!exportLaz(output_file_name, pointcloud, intensity, timestamps, 0, 0, 0))
                    spdlog::error("problem with saving file: '{}'", output_file_name);
            }
        }
        ImGui::EndDisabled();

        ImGui::Separator();

        ImGui::PushItemWidth(ImGuiNumberWidth);
        ImGui::InputDouble("Distance bucket [m]", &distance_bucket);
        ImGui::InputDouble("Polar angle [deg]", &polar_angle_deg);
        ImGui::InputDouble("Azimutal angle [deg]", &azimutal_angle_deg);
        ImGui::InputDouble("Max distance LiDAR", &max_distance_lidar);
        ImGui::InputInt("robust_and_accurate_lidar_odometry_iterations", &robust_and_accurate_lidar_odometry_iterations);
        ImGui::Checkbox("Use multithread", &useMultithread);
        ImGui::Text("Pose component weights for optimization:");
        if (ImGui::IsItemHovered())
        {
            ImGui::BeginTooltip();
            ImGui::Text("Value guideline:");
            ImGui::Text("1e6: almost rigid motion, prior dominates (default)");
            ImGui::Text("1e4: small corrections allowed");
            ImGui::Text("1e2: free alignment");
            ImGui::Text("  0: motion model ignored");
            ImGui::EndTooltip();
        }
        ImGui::InputDouble("wx", &wx);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Translation penaltie for %s", xText);
        ImGui::InputDouble("wy", &wy);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Translation penaltie for %s", yText);
        ImGui::InputDouble("wz", &wz);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Translation penaltie for %s", zText);
        ImGui::InputDouble("wom", &wom);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(omText);
        ImGui::InputDouble("wfi", &wfi);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(fiText);
        ImGui::InputDouble("wka", &wka);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(kaText);
        ImGui::PopItemWidth();

        ImGui::NewLine();

        if (ImGui::Button("Optimize"))
            optimize();

        ImGui::Separator();

        if (ImGui::Button("Print to console debug text"))
        {
            double max_diff = 0;
            if (index_rendered_points_local >= 0 && index_rendered_points_local < all_data.size())
            {
                for (size_t i = 0; i < all_data[index_rendered_points_local].points_local.size(); i++)
                {
                    auto lower = std::lower_bound(
                        all_data[index_rendered_points_local].timestamps.begin(),
                        all_data[index_rendered_points_local].timestamps.end(),
                        all_data[index_rendered_points_local].points_local[i].timestamp,
                        [](std::pair<double, double> lhs, double rhs) -> bool
                        {
                            return lhs.first < rhs;
                        });

                    int index_pose = std::distance(all_data[index_rendered_points_local].timestamps.begin(), lower) - 1;

                    spdlog::info(
                        "poses {}/{}: point TS [s] - pose TS [s] = ... [s]",
                        index_pose,
                        all_data[index_rendered_points_local].poses.size());

                    if (index_pose >= 0 && index_pose < all_data[index_rendered_points_local].poses.size())
                    {
                        spdlog::info(
                            "{:.20g} - {:.20g} = {:.20g}",
                            all_data[index_rendered_points_local].points_local[i].timestamp,
                            all_data[index_rendered_points_local].timestamps[index_pose].first,
                            all_data[index_rendered_points_local].points_local[i].timestamp -
                                all_data[index_rendered_points_local].timestamps[index_pose].first);

                        if (fabs(
                                all_data[index_rendered_points_local].points_local[i].timestamp -
                                all_data[index_rendered_points_local].timestamps[index_pose].first) > max_diff)
                        {
                            // spdlog::info("{:.20g}", all_data[index_rendered_points_local].points_local[i].timestamp);
                            max_diff = fabs(
                                all_data[index_rendered_points_local].points_local[i].timestamp -
                                all_data[index_rendered_points_local].timestamps[index_pose].first);
                        }
                    }
                }
                spdlog::info("max_diff: {} [s]", max_diff);
                spdlog::info("----------------");
                for (size_t k = 0; k < all_data[index_rendered_points_local].timestamps.size(); k++)
                    spdlog::info("{:.20g}", all_data[index_rendered_points_local].timestamps[k].first);
            }
        }
    }

    ImGui::End();
}

//! Absolute LiDAR time of chunk `i`'s first point [s].
static double chunkStartSec(int i)
{
    return all_data[i].points_local.front().timestamp;
}

//! Time the playback bar spans [s]: from the first chunk's start to the last chunk's last point.
static double playbackDurationSec()
{
    return std::max(0.0, all_data.back().points_local.back().timestamp - chunkStartSec(0));
}

//! Chunk shown at the playhead: the last one starting at or before it.
//! @param t time since the first chunk's start [s]
static int chunkAtSec(double t)
{
    const double abs_t = chunkStartSec(0) + t;
    const auto it = std::upper_bound(
        all_data.begin(),
        all_data.end(),
        abs_t,
        [](double lhs, const AllData& rhs)
        {
            return lhs < rhs.points_local.front().timestamp;
        });
    return std::max(0, static_cast<int>(std::distance(all_data.begin(), it)) - 1);
}

//! "YYYY-MM-DD HH:MM:SS.mmm UTC" for a Unix-epoch time; empty when `sec` is not one.
//! LiDARs synced to PTP/GNSS count from 1970; unsynced ones count from power-on, which
//! stays far below the year-2000 cutoff.
static std::string epochToUtcString(double sec)
{
    if (!(sec >= 946684800.0 && sec < 4102444800.0)) // 2000-01-01 .. 2100-01-01
        return {};
    const long long totalMs = std::llround(sec * 1000.0);
    const std::time_t whole = static_cast<std::time_t>(totalMs / 1000);
    std::tm tm{};
#ifdef _WIN32
    gmtime_s(&tm, &whole);
#else
    gmtime_r(&whole, &tm);
#endif
    char buf[48];
    const size_t n = std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
    std::snprintf(buf + n, sizeof(buf) - n, ".%03d UTC", static_cast<int>(totalMs % 1000));
    return buf;
}

//! Plays or pauses, replaying from the start once the end was reached -- shared by the
//! Play/Pause button and Space.
static void togglePlayback()
{
    if (!playback_playing && playhead_sec >= playbackDurationSec())
    {
        playhead_sec = 0.0;
        index_rendered_points_local = 0;
        playhead_index = 0;
    }
    playback_playing = !playback_playing;
}

//! Re-anchors the playhead on a chunk picked elsewhere (arrow keys, index field, Rebin),
//! handles Space and advances the playhead while playing. Needs a valid index_rendered_points_local.
static void updatePlayback()
{
    const ImGuiIO& io = ImGui::GetIO();
    if (index_rendered_points_local != playhead_index)
        playhead_sec = chunkStartSec(index_rendered_points_local) - chunkStartSec(0);

    if (!io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Space, false))
        togglePlayback();

    if (playback_playing)
    {
        const double duration = playbackDurationSec();
        playhead_sec += io.DeltaTime * playback_speed;
        if (playhead_sec >= duration)
        {
            playhead_sec = duration;
            playback_playing = false;
        }
        index_rendered_points_local = chunkAtSec(playhead_sec);
    }
    playhead_index = index_rendered_points_local;
}

//! Bar along the bottom of the window: Play/Pause, playhead time, speed, chunk index,
//! chunk timestamp and a scrubbable timeline.
static void playbackBar()
{
    const double duration = playbackDurationSec();
    // The timeline starts at the first chunk.
    auto pos = [duration](double t)
    {
        return static_cast<float>((t - chunkStartSec(0)) / duration);
    };

    // Motionless segments as green bands on the track, and the LAZ and IMU files as
    // Gantt-style lanes under it, alternating shades telling neighbours apart.
    std::vector<raylib_widgets::TimelineSpan> spans;
    std::vector<raylib_widgets::TimelineLane> lanes;
    if (duration > 0.0)
    {
        for (const auto& [from, to] : motionless_segments)
            if (pos(to) >= 0.f && pos(from) <= 1.f)
                spans.push_back({ pos(from), pos(to), IM_COL32(80, 200, 120, 110), "motionless" });

        if (show_file_lanes)
        {
            const auto addLane =
                [&](std::string name, std::string_view unit, const std::vector<InputFileSpan>& files, ImU32 shade, ImU32 altShade)
            {
                raylib_widgets::TimelineLane lane{ std::move(name), {} };
                for (const InputFileSpan& f : files)
                {
                    if (f.count == 0)
                        continue;
                    std::ostringstream label;
                    label << fs::path(f.file).filename().string() << "\n"
                          << std::fixed << std::setprecision(3) << f.first - chunkStartSec(0) << " .. " << f.last - chunkStartSec(0)
                          << " s (" << f.last - f.first << " s), " << f.count << " " << unit;
                    lane.bars.push_back({ pos(f.first), pos(f.last), lane.bars.size() % 2 == 0 ? shade : altShade, label.str() });
                }
                if (!lane.bars.empty())
                    lanes.push_back(std::move(lane));
            };
            addLane("LAZ", "points", file_spans.laz, IM_COL32(80, 140, 230, 255), IM_COL32(50, 100, 190, 255));
            addLane("IMU", "samples", file_spans.imu, IM_COL32(230, 150, 60, 255), IM_COL32(190, 110, 40, 255));
        }
    }

    const ImGuiStyle& style = ImGui::GetStyle();
    const float timelineH = 18.f + ImGui::GetTextLineHeight();
    const float barH = style.WindowPadding.y * 2.f + ImGui::GetFrameHeight() + style.ItemSpacing.y + timelineH +
        raylib_widgets::kTimelineLaneHeight * static_cast<float>(lanes.size());
    // NoNav: Space must not also press a focused bar button, and the arrows keep stepping chunks.
    if (ImGui::BeginViewportSideBar(
            "##playback",
            ImGui::GetMainViewport(),
            ImGuiDir_Down,
            barH,
            ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoNav))
    {
        if (ImGui::Button(playback_playing ? "Pause" : "Play", ImVec2(60.f, 0.f)))
            togglePlayback();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Space");
        ImGui::SameLine();
        ImGui::Text("%7.1f / %.1f s", playhead_sec, duration);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(160.f);
        ImGui::SliderFloat("Speed", &playback_speed, 0.1f, 50.f, "%.1fx", ImGuiSliderFlags_Logarithmic);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Playback rate, as a multiple of real time (" SHORTCUT_CTRL "+click to type)");

        ImGui::SameLine();
        ImGui::Dummy(ImVec2(20, 0));
        ImGui::SameLine();
        ImGui::TextUnformatted("Index:");
        ImGui::SameLine();
        int tempIndex = index_rendered_points_local;
        ImGui::SetNextItemWidth(ImGuiNumberWidth);
        if (ImGui::InputInt("##irpli", &tempIndex, 1, 10))
            index_rendered_points_local = std::clamp(tempIndex, 0, static_cast<int>(all_data.size()) - 1);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", laz_files[indexes_to_filename[index_rendered_points_local]].c_str());
        ImGui::SameLine();
        ImGui::Text("/ %d", static_cast<int>(all_data.size()) - 1);

        ImGui::SameLine();
        ImGui::Dummy(ImVec2(20, 0));
        ImGui::SameLine();
        const double ts = chunkStartSec(index_rendered_points_local);
        const std::string utc = epochToUtcString(ts);
        if (utc.empty())
            ImGui::Text("Timestamp: %.6f [s]", ts);
        else
            ImGui::Text("Timestamp: %s", utc.c_str());
        if (ImGui::IsItemHovered())
        {
            if (utc.empty())
                ImGui::SetTooltip("Click to copy to clipboard");
            else
                ImGui::SetTooltip("%.6f [s] since 1970-01-01 UTC\nClick to copy to clipboard", ts);
        }
        if (ImGui::IsItemClicked())
        {
            char tmp[64];
            snprintf(tmp, sizeof(tmp), "%.6f", ts);
            ImGui::SetClipboardText(tmp);
        }

        float progress = duration > 0.0 ? static_cast<float>(playhead_sec / duration) : 0.f;
        if (raylib_widgets::timeline("##timeline", progress, duration, timelineH, spans, lanes))
        {
            playhead_sec = progress * duration;
            index_rendered_points_local = chunkAtSec(playhead_sec);
            playhead_index = index_rendered_points_local;
        }
    }
    ImGui::End();
}

//! Writes the points of every motionless segment to `folder`/motionless_NNN.laz, in the LiDAR frame and
//! with their recorded timestamps.
static void saveMotionlessSegments(const fs::path& folder)
{
    std::vector<std::vector<Eigen::Vector3d>> points(motionless_segments.size());
    std::vector<std::vector<unsigned short>> intensities(motionless_segments.size());
    std::vector<std::vector<double>> timestamps(motionless_segments.size());

    // The segments are sorted and disjoint, so a point can only fall into the last one starting before it.
    for (const auto& file_points : g_points_per_file)
    {
        for (const auto& p : file_points)
        {
            const auto next = std::upper_bound(
                motionless_segments.begin(),
                motionless_segments.end(),
                p.timestamp,
                [](double t, const std::pair<double, double>& segment)
                {
                    return t < segment.first;
                });
            if (next == motionless_segments.begin())
                continue;
            const size_t s = static_cast<size_t>(std::distance(motionless_segments.begin(), next)) - 1;
            if (p.timestamp > motionless_segments[s].second)
                continue;
            points[s].push_back(p.point);
            intensities[s].push_back(static_cast<unsigned short>(p.intensity));
            timestamps[s].push_back(p.timestamp);
        }
    }

    for (size_t s = 0; s < motionless_segments.size(); s++)
    {
        const auto [from, to] = motionless_segments[s];
        std::ostringstream name;
        name << "motionless_" << std::setw(3) << std::setfill('0') << s << ".laz";
        const fs::path file = folder / name.str();
        if (points[s].empty())
        {
            spdlog::warn("motionless segment {} has no points, '{}' not written", s, file.string());
            continue;
        }
        const double origin = chunkStartSec(0);
        if (exportLaz(file.string(), points[s], intensities[s], timestamps[s]))
            spdlog::info("saved '{}': {:.3f} .. {:.3f} s, {} points", file.string(), from - origin, to - origin, points[s].size());
        else
            spdlog::error("problem with saving file: '{}'", file.string());
    }
}

void display()
{
    ImGuiIO& io = ImGui::GetIO();
    rlViewport(0, 0, GetRenderWidth(), GetRenderHeight());

    ClearBackground(ColorFromNormalized(Vector4{ bg_color.x * bg_color.w, bg_color.y * bg_color.w, bg_color.z * bg_color.w, bg_color.w }));
    rlEnableDepthTest();

    rlMatrixMode(RL_PROJECTION);
    rlLoadIdentity();

    updateCameraTransition();

    viewLocal = Eigen::Affine3f::Identity();

    if (!is_ortho)
    {
        reshape((int)io.DisplaySize.x, (int)io.DisplaySize.y);

        viewLocal.translate(rotation_center);

        viewLocal.translate(Eigen::Vector3f(translate_x, translate_y, translate_z));
        if (!lock_z)
            viewLocal.rotate(Eigen::AngleAxisf(rotate_x * DEG_TO_RAD, Eigen::Vector3f::UnitX()));
        else
            viewLocal.rotate(Eigen::AngleAxisf(-90.0 * DEG_TO_RAD, Eigen::Vector3f::UnitX()));
        viewLocal.rotate(Eigen::AngleAxisf(rotate_y * DEG_TO_RAD, Eigen::Vector3f::UnitZ()));

        viewLocal.translate(-rotation_center);

        rlMultMatrixf(viewLocal.matrix().data());
    }
    else
        updateOrthoView();
    captureFrameMatrices();

    //
    /* glPointSize(point_size);
     glBegin(GL_POINTS);
     if (index_rendered_points_local >= 0 && index_rendered_points_local < all_points_local.size())
     {
         for (size_t i = 0; i < all_points_local[index_rendered_points_local].size(); i++)
         {
             if (all_lidar_ids[index_rendered_points_local][i] == 0)
             {
                 glColor3f(pc_color.x, pc_color.y, pc_color.z);
             }
             else
             {
                 glColor3f(pc_color2.x, pc_color2.y, pc_color2.z);
             }
             glVertex3f(all_points_local[index_rendered_points_local][i].point.x(),
     all_points_local[index_rendered_points_local][i].point.y(), all_points_local[index_rendered_points_local][i].point.z());
         }
     }
     glEnd();
     glPointSize(1);*/

    beginPoints(point_size);
    if (index_rendered_points_local >= 0 && index_rendered_points_local < all_data.size())
    {
        double max_diff = 0.0;
        float max_intensity = 0.0f;
        const IntensityRange range = intensityRange(all_data[index_rendered_points_local].points_local);
        for (size_t i = 0; i < all_data[index_rendered_points_local].points_local.size(); i++)
        {
            if (color_by_intensity && all_data[index_rendered_points_local].points_local[i].intensity > max_intensity)
                max_intensity = all_data[index_rendered_points_local].points_local[i].intensity;

            auto lower = std::lower_bound(
                all_data[index_rendered_points_local].timestamps.begin(),
                all_data[index_rendered_points_local].timestamps.end(),
                all_data[index_rendered_points_local].points_local[i].timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                {
                    return lhs.first < rhs;
                });
            int index_pose = std::distance(all_data[index_rendered_points_local].timestamps.begin(), lower) - 1;
            if (index_pose >= 0 && index_pose < all_data[index_rendered_points_local].poses.size())
            {
                if (fabs(
                        all_data[index_rendered_points_local].points_local[i].timestamp -
                        all_data[index_rendered_points_local].timestamps[index_pose].first) > max_diff)
                {
                    max_diff = fabs(
                        all_data[index_rendered_points_local].points_local[i].timestamp -
                        all_data[index_rendered_points_local].timestamps[index_pose].first);
                }
            }
        }
        const float inv_max_intensity = max_intensity > 0.0f ? 1.0f / max_intensity : 0.0f;

        for (size_t i = 0; i < all_data[index_rendered_points_local].points_local.size(); i++)
        {
            auto lower = std::lower_bound(
                all_data[index_rendered_points_local].timestamps.begin(),
                all_data[index_rendered_points_local].timestamps.end(),
                all_data[index_rendered_points_local].points_local[i].timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                {
                    return lhs.first < rhs;
                });

            int index_pose = std::distance(all_data[index_rendered_points_local].timestamps.begin(), lower) - 1;

            if (max_diff < 0.1)
            {
                if (index_pose >= 0 && index_pose < all_data[index_rendered_points_local].poses.size())
                {
                    // if (fabs(all_data[index_rendered_points_local].timestamps[index_pose].first -
                    // all_data[index_rendered_points_local].points_local[i].timestamp) < 0.001)
                    //{
                    Eigen::Affine3d m = all_data[index_rendered_points_local].poses[index_pose];
                    Eigen::Vector3d p = m * all_data[index_rendered_points_local].points_local[i].point;

                    if (color_by_intensity)
                    {
                        float ii = all_data[index_rendered_points_local].points_local[i].intensity * inv_max_intensity;
                        ii = std::clamp(ii, 0.0f, 1.0f);
                        if (intensity_gamma != 1.0f)
                            ii = std::pow(ii, intensity_gamma);
                        color3f(ii, ii, ii);
                    }
                    else
                    {
                        const ImVec4& c = all_data[index_rendered_points_local].lidar_ids[i] == 0 ? pc_color : pc_color2;
                        if (intensity_shading)
                            color3fIntensityShaded(c.x, c.y, c.z, all_data[index_rendered_points_local].points_local[i].intensity, range);
                        else
                            color3f(c.x, c.y, c.z);
                    }

                    pointVertex3f(p.x(), p.y(), p.z());
                    //}
                }
            }
        }
    }
    endPoints();

    if (index_rendered_points_local >= 0 && index_rendered_points_local < all_data.size())
    {
        for (size_t i = 0; i < all_data[index_rendered_points_local].points_local.size(); i++)
        {
            auto lower = std::lower_bound(
                all_data[index_rendered_points_local].timestamps.begin(),
                all_data[index_rendered_points_local].timestamps.end(),
                all_data[index_rendered_points_local].points_local[i].timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                {
                    return lhs.first < rhs;
                });

            int index_pose = std::distance(all_data[index_rendered_points_local].timestamps.begin(), lower) - 1;

            if (index_pose >= 0 && index_pose < all_data[index_rendered_points_local].poses.size())
            {
                /*Eigen::Affine3d m = all_data[index_rendered_points_local].poses[index_pose];
                Eigen::Vector3d p = m * all_data[index_rendered_points_local].points_local[i].point;

                if (all_data[index_rendered_points_local].lidar_ids[i] == 0)
                {
                    glColor3f(pc_color.x, pc_color.y, pc_color.z);
                }
                else
                {
                    glColor3f(pc_color2.x, pc_color2.y, pc_color2.z);
                }
                glVertex3f(p.x(), p.y(), p.z());*/

                // Drawn 1 px wide: the core-profile context has no wide lines (was glLineWidth(2)).
                Eigen::Affine3d m = all_data[index_rendered_points_local].poses[index_pose];
                rlBegin(RL_LINES);
                rlColor3f(1.0f, 0.0f, 0.0f);
                rlVertex3f(m(0, 3), m(1, 3), m(2, 3));
                rlVertex3f(m(0, 3) + m(0, 0), m(1, 3) + m(1, 0), m(2, 3) + m(2, 0));

                rlColor3f(0.0f, 1.0f, 0.0f);
                rlVertex3f(m(0, 3), m(1, 3), m(2, 3));
                rlVertex3f(m(0, 3) + m(0, 1), m(1, 3) + m(1, 1), m(2, 3) + m(2, 1));

                rlColor3f(0.0f, 0.0f, 1.0f);
                rlVertex3f(m(0, 3), m(1, 3), m(2, 3));
                rlVertex3f(m(0, 3) + m(0, 2), m(1, 3) + m(1, 2), m(2, 3) + m(2, 2));
                rlEnd();
                break;
            }
        }
    }

    if (show_rgd_nn)
    {
        rlBegin(RL_LINES);
        rlColor3f(0, 0, 0);
        for (const auto& nn : rgd_nn)
        {
            rlVertex3f(nn.first.x(), nn.first.y(), nn.first.z());
            rlVertex3f(nn.second.x(), nn.second.y(), nn.second.z());
        }
        rlEnd();
    }

    if (show_mean_cov)
    {
        for (const auto& mc : mean_cov)
            draw_ellipse(mc.second, mc.first, Eigen::Vector3f(1, 0, 0), 1);
    }

    showAxes();

    rlImGuiBegin();

    ShowMainDockSpace();

    view_kbd_shortcuts();

    const auto dropped = takeDroppedFiles();
    if (!dropped.empty())
        openRecording(dropped);

    if (all_data.size() > 0)
    {
        if ((!io.KeyCtrl && !io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_RightArrow, true)) || ImGui::IsKeyPressed(ImGuiKey_PageUp, true) ||
            ImGui::IsKeyPressed(ImGuiKey_KeypadAdd, true))
            index_rendered_points_local += 1;
        if ((!io.KeyCtrl && !io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_LeftArrow, true)) ||
            ImGui::IsKeyPressed(ImGuiKey_PageDown, true) || ImGui::IsKeyPressed(ImGuiKey_KeypadSubtract, true))
            index_rendered_points_local -= 1;

        if (index_rendered_points_local < 0)
            index_rendered_points_local = 0;
        if (index_rendered_points_local >= all_data.size())
            index_rendered_points_local = all_data.size() - 1;

        updatePlayback();
    }

    // ask to load the nearest photo
    if (show_cameras_data && index_rendered_points_local >= 0 && index_rendered_points_local < indexes_to_filename.size())
    {
        double ts = all_data[index_rendered_points_local].points_local[0].timestamp; // * 1e9;
        render_nearest_photo(ts);
    }

    if (ImGui::BeginMainMenuBar())
    {
        {
            if (ImGui::Button("Open folder"))
                openFolder();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Select folder containing files for analyze (" SHORTCUT_CTRL "+O), or drop folders/files on the window");

            ImGui::SameLine();

            if (ImGui::ArrowButton("##menuArrow", ImGuiDir_Down))
                ImGui::OpenPopup("OpenMenu");

            if (ImGui::BeginPopup("OpenMenu"))
            {
                if (ImGui::MenuItem("Open files"))
                    openFiles();
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Select the files of a recording (Mandeye LAZ/CSV, ROS1 bag, MCAP, ...), or drop them on the window");
                ImGui::MenuItem("Skip first file", nullptr, &skip_first_file);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Drop the points of the first LAZ file on the next load, as step 1 does");

                ImGui::Separator();
                if (ImGui::MenuItem("Save motionless segments as LAZ", nullptr, false, is_init && !motionless_segments.empty()))
                {
                    const std::string folder = mandeye::fd::SelectFolder("Select folder for motionless segments");
                    if (!folder.empty())
                        saveMotionlessSegments(folder);
                }
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    ImGui::SetTooltip("Write the points of each green 'motionless' band to its own motionless_NNN.laz in a chosen folder");

                ImGui::EndPopup();
            }

            ImGui::SameLine();
            ImGui::SetNextItemWidth(ImGuiNumberWidth);
            ImGui::InputInt("Load every Nth point", &load_decimation, 1, 10);
            if (load_decimation < 1)
                load_decimation = 1;
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Read only every Nth point of each file on the next load (1 keeps all): less memory, faster load");

            ImGui::SameLine();
            ImGui::Dummy(ImVec2(20, 0));
            ImGui::SameLine();
        }

        if (ImGui::BeginMenu("View"))
        {
            ImGui::SetNextItemWidth(ImGuiNumberWidth);
            ImGui::InputInt("Points size", &point_size);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("keyboard 1-9 keys");
            if (point_size < 1)
                point_size = 1;
            else if (point_size > 10)
                point_size = 10;

            ImGui::Separator();

            if (ImGui::MenuItem("Orthographic", "key O", &is_ortho))
            {
                // The top view starts north up; a side view keeps its direction.
                if (is_ortho && !camera.orthoSideView)
                {
                    new_rotation_center = rotation_center;
                    new_rotate_x = 0.0;
                    new_rotate_y = 0.0;
                    new_translate_x = translate_x;
                    new_translate_y = translate_y;
                    new_translate_z = translate_z;
                    camera_transition_active = true;
                }
            }

            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Switch between perspective view (3D) and orthographic view (2D/flat)");

            ImGui::MenuItem("Show axes", "key X", &show_axes);
            ImGui::MenuItem("Show compass/ruler", "key C", &compass_ruler);

            ImGui::MenuItem("Lock Z", "Shift + Z", &lock_z, !is_ortho);

            ImGui::Separator();

            ImGui::BeginDisabled(!is_init);
            if (ImGui::MenuItem("Show RGD / NN", nullptr, &show_rgd_nn))
            {
                if (show_rgd_nn)
                    rgd_nn = get_nn();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Show Regular/Range Grid Data / Nearest Neighbors");

            if (ImGui::MenuItem("Show mean covs", nullptr, &show_mean_cov))
            {
                if (show_mean_cov)
                    mean_cov = get_mean_cov();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Show the mean and covariance ellipsoid representation");

            ImGui::MenuItem("Show IMU data", nullptr, &show_imu_data);
            ImGui::MenuItem("Show files on the timeline", nullptr, &show_file_lanes);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("LAZ and IMU csv files as lanes under the playback timeline, Gantt-style");
            ImGui::MenuItem("Show cameras data", nullptr, &show_cameras_data);

            ImGui::MenuItem("Intensity shading", nullptr, &intensity_shading);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Shade the point cloud colors by LiDAR intensity");
            ImGui::MenuItem("Color by intensity", nullptr, &color_by_intensity);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Render points as grayscale from LiDAR intensity (normalized to current block max)");
            if (color_by_intensity)
            {
                ImGui::SetNextItemWidth(ImGuiNumberWidth);
                ImGui::SliderFloat("Intensity gamma", &intensity_gamma, 0.1f, 3.0f, "%.2f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Gamma applied to normalized intensity (<1 brightens, >1 darkens)");
            }
            ImGui::EndDisabled();

            ImGui::Separator();

            if (ImGui::BeginMenu("Colors"))
            {
                ImGui::ColorEdit3("Background", (float*)&bg_color, ImGuiColorEditFlags_NoInputs);
                ImGui::ColorEdit3("Point cloud 1", (float*)&pc_color, ImGuiColorEditFlags_NoInputs);
                ImGui::ColorEdit3("Point cloud 2", (float*)&pc_color2, ImGuiColorEditFlags_NoInputs);

                ImGui::EndMenu();
            }

            ImGui::Separator();

            ImGui::MenuItem("Settings", nullptr, &is_settings_gui);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Show power user settings window with more parameters");

            ImGui::EndMenu();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Scene view relevant parameters");

        camMenu();

        ImGui::SameLine();
        ImGui::Dummy(ImVec2(20, 0));
        ImGui::SameLine();
        ImGui::Text("(%.1f FPS)", ImGui::GetIO().Framerate);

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

    if (!all_data.empty())
        playbackBar();

    info_window(infoLines, appShortcuts);

    end3DAndDrawLabels();

    if (compass_ruler)
        drawMiniCompassWithRuler();

    if (show_cameras_data && photos::photo_texture_cam0)
    {
        if (ImGui::Begin("CAM0"))
        {
            using namespace photos;
            ImGui::Text("fn name: %s ", photos::imgToShowFn.c_str());
            ImGui::Text("timestamp:  %s", std::to_string(photos::nearestTs).c_str());
            // get available size
            DisplayImageFit((ImTextureID)photos::photo_texture_cam0, photo_width_cam0, photo_height_cam0);
        }

        ImGui::End();
    }

    if (show_imu_data)
        imu_data_gui();

    if (is_settings_gui)
        settings_gui();

    if (source_config_ui)
        source_config_window();

    if (!load_warning.empty())
        load_warning_window();

    rlImGuiEnd();
}

void mouse(int glut_button, int state, int x, int y)
{
    ImGuiIO& io = ImGui::GetIO();

    if (!io.WantCaptureMouse)
    {
        if (glut_button == GLUT_MIDDLE_BUTTON && state == GLUT_DOWN && io.KeyCtrl)
        {
        }

        if (state == GLUT_DOWN)
        {
            mouse_buttons |= 1 << glut_button;
        }
        else if (state == GLUT_UP)
        {
            mouse_buttons = 0;
        }
        mouse_old_x = x;
        mouse_old_y = y;
    }
}

int main(int argc, char* argv[])
{
    try
    {
        if (checkClHelp(argc, argv))
        {
            std::cout << winTitle << "\n\n"
                      << "USAGE:\n"
                      << std::filesystem::path(argv[0]).stem().string() << " <input_folder> /?\n\n"
                      << "where\n"
                      << "   <input_folder>       Path where scan files are located (*.csv, *.laz, *.sn)\n"
                      << "   -h, /h, --help, /?   Show this help and exit\n\n";

            return 0;
        }

        initGL(&argc, argv, winTitle, display, mouse);
        ImPlot::CreateContext();

        if (argc == 2 && fs::exists(argv[1]))
            openRecording({ argv[1] });

        mainLoop();

        ImPlot::DestroyContext();
        if (photos::photo_texture_cam0 != 0)
            rlUnloadTexture(photos::photo_texture_cam0);
        shutdownGL();
    } catch (const std::bad_alloc& e)
    {
        spdlog::error("System is out of memory : {}", e.what());
        mandeye::fd::OutOfMemMessage();
    } catch (const std::exception& e)
    {
        spdlog::error(e.what());
    } catch (...)
    {
        spdlog::error("Unknown fatal error occurred!");
    }

    return 0;
}