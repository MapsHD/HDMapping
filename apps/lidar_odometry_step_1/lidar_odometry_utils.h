#pragma once

#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <pch/pch.h>
#include <vector>

#include <ankerl/unordered_dense.h>

#include <Eigen/Dense>
#include <HDMapping/PoseInterpolation.h>
#include <common/include/cauchy.h>
#include <laszip/laszip_api.h>
#include <nlohmann/json.hpp>
#include <vqf.hpp>

#include <HDMapping/HDMAPPING_ConfigureInfo.hpp>

#include "output_folders.h"
#include "point_to_point_sums.h"
#include "pose_chain_solver.h"

#include <Core/lidar_hessian.h>
#include <Core/ndt.h>
#include <Core/structures.h>
#include <Core/transformations.h>

#include <python-scripts/constraints/constraint_fixed_parameter_jacobian.h>
#include <python-scripts/constraints/relative_pose_tait_bryan_wc_jacobian.h>
#include <python-scripts/constraints/smoothness_tait_bryan_wc_jacobian.h>
#include <python-scripts/point-to-feature-metrics/point_to_line_tait_bryan_wc_jacobian.h>
#include <python-scripts/point-to-point-metrics/point_to_point_source_to_target_tait_bryan_wc_jacobian.h>
#include <python-scripts/point-to-point-metrics/point_to_point_source_to_target_tait_bryan_wc_jacobian_simplified.h>

#if WITH_GUI == 1
#include <imgui.h>
#endif

namespace fs = std::filesystem;

using NDTBucketMapType = ankerl::unordered_dense::map<uint64_t, NDT::Bucket>;
using NDTBucketMapType2 = ankerl::unordered_dense::map<uint64_t, NDT::Bucket2>;

// Helper function for getting software version from CMake macros
inline std::string get_software_version()
{
    return HDMAPPING_CONFIGURE_PROJECT_VERSION;
}

struct RawCloudLoader; // raw_cloud_loader.h: raw point clouds loaded per file during step 1
struct LoadProgress; // recording_source.h: progress of load_data
class RunReport;
class PointsGlobalSpill; // points_global_spill.h: step 2's map buffer kept in a file

//! A stretch at rest found by the IMU rest detection in compute_step_1.
struct StationarySegment
{
    double t_start = 0.0; //!< LiDAR-clock time [s]
    double t_end = 0.0; //!< LiDAR-clock time [s]
    std::vector<int> worker_indices; //!< its nodes in worker_data; empty when the stretch was too short to handle
};

//! What compute_step_1 does with a long enough stretch at rest (LidarOdometryParams::stationary_mode).
enum class StationaryMode
{
    Off, //!< "off": no rest detection
    Merge, //!< "merge": one node with one fixed pose, no odometry, added to the map once
    SkipMapUpdate, //!< "skip_map_update": ordinary chunks with odometry, kept out of the map
};

//! Parses "off", "merge" or "skip_map_update"; anything else is Off.
StationaryMode parse_stationary_mode(const std::string& mode);

struct LidarOdometryParams
{
    // version information - automatically generated from CMake build system
    std::string software_version = get_software_version();
    std::string config_version = "1.0";
    std::string build_date = __DATE__;

    // performance
    bool useMultithread = true;
    double real_time_threshold_seconds = 10.0; // for realtime use: threshold_nr_poses * 0.005, where 0.005 is related with IMU frequency

    // memory (results are unchanged by either option; see doc/virtual_memory.md)
    // load each raw point-cloud file when step 1 reaches its time range and free it once step 1 has passed it,
    // instead of holding every file in memory before step 1 starts
    bool lazy_load_raw_clouds = true;
    // non-empty: keep step 2's map buffer (every frame's points between sliding-window resets) in a temporary file
    // in this directory instead of in memory; the file is removed when step 2 ends
    std::string points_global_spill_directory = "";

    // runtime state of the two options above, not parameters (not saved to the parameter file)
    std::shared_ptr<RawCloudLoader> raw_cloud_loader;
    PointsGlobalSpill* points_global_spill = nullptr;
    std::shared_ptr<RunReport> run_report; // runtime accounting, never a processing parameter
    std::shared_ptr<LoadProgress> load_progress; // optional: load_data publishes its progress here for a GUI

    // Optional GUI observer, called by the producer only at safe trajectory boundaries.
    std::function<void(const std::vector<WorkerData>&, bool)> publish_trajectory;
    std::function<void(const Eigen::Vector3d&)> publish_processing_head; // completed worker, never the predicted tail
    std::function<void(const LidarHessian&)> publish_lidar_hessian; // once per worker

    // filter points
    bool skip_first_file = true; // drop the first LAZ file's points during load (IMU data is kept)
    double filter_threshold_xy_inner = 0.3; // filtering points during load
    double filter_threshold_xy_outer = 70.0; // filtering points during load
    double decimation = 0.01; // filtering points during load
    double threshould_output_filter = 0.5; // for export --> all points xyz.norm() < threshould_output_filter will be removed
    int min_counter_concatenated_trajectory_nodes = 10; // for export

    // IMU: > 0 averages the IMU samples to this rate [Hz] during load (one trajectory node per sample), e.g. 207 for
    // the 1451 Hz Murata IMU; <= 0 uses every sample
    double imu_target_rate_hz = -1.0;
    // IMU: rotation from the IMU frame to the lidar frame applied to the IMU readings during load (v_lidar = q * v_imu),
    // e.g. w = z = 0.7071 for an IMU turned +90 deg about z; identity (w = 1) leaves them unchanged
    double imu_offset_qw = 1.0;
    double imu_offset_qx = 0.0;
    double imu_offset_qy = 0.0;
    double imu_offset_qz = 0.0;

    // Frame mounting angles [deg]: rotation from the LiDAR frame to the body frame.
    // roll -> about body X, pitch -> about body Y. Applied to points and IMU during load.
    double angle_frame_roll_deg = 0.0;
    double angle_frame_pitch_deg = 0.0;
    // If true, roll/pitch are estimated from the accelerometer of the first rest window
    // (IMU still in LiDAR frame, before rotate_imu); the two fields above become outputs.
    bool angle_frame_auto = false;
    double angle_frame_auto_rest_s = 10.0; // duration of the initial rest window [s]
    int angle_frame_auto_min_samples = 100; // min IMU samples in that window

    // AHRS type selection: false = Fusion (Madgwick, default), true = VQF
    bool use_vqf = false;

    // Fusion (Madgwick) AHRS parameters
    bool fusionConventionNwu = true;
    bool fusionConventionEnu = false;
    bool fusionConventionNed = false;
    double fusion_gain = 0.5; // complementary filter gain (0-1, higher = more accelerometer trust)

    // VQF core
    double vqf_tauAcc = 0.5; // accelerometer time constant [s] (higher = more gyro trust)

    // VQF gyroscope bias estimation
    bool vqf_motionBiasEstEnabled = true; // estimate gyro bias during motion
    bool vqf_restBiasEstEnabled = true; // estimate gyro bias during rest
    double vqf_biasSigmaInit = 0.5; // initial bias uncertainty [°/s]
    double vqf_biasForgettingTime = 100.0; // time for uncertainty to grow 0→0.1 °/s [s]
    double vqf_biasClip = 2.0; // max expected gyro bias [°/s]
    double vqf_biasSigmaMotion = 0.1; // converged bias uncertainty during motion [°/s]
    double vqf_biasVerticalForgettingFactor = 0.0001; // forgetting for unobservable vertical bias
    double vqf_biasSigmaRest = 0.03; // converged bias uncertainty during rest [°/s]

    // VQF rest detection
    double vqf_restMinT = 1.5; // time threshold for rest detection [s]
    double vqf_restFilterTau = 0.5; // LP filter time constant for rest detection [s]
    double vqf_restThGyr = 2.0; // gyro threshold for rest detection [°/s]
    double vqf_restThAcc = 0.5; // acc threshold for rest detection [m/s²]

    // Stationary segments: rest detection from the accelerometer (its own VQF, independent of the AHRS above). A stretch at
    // rest of at least stationary_min_duration is handled as stationary_mode says: "off", "merge" or "skip_map_update"
    // (see StationaryMode).
    std::string stationary_mode = "off";
    double stationary_rest_min_t = 1.5; // time the IMU must be still before rest is detected [s]
    double stationary_rest_th_acc = 0.5; // acc threshold for rest detection [m/s²]
    double stationary_min_duration = 10.0; // shortest stretch at rest that is handled [s]
    std::vector<StationarySegment> stationary_segments; // detected by the last compute_step_1

    // runtime state, not a parameter: LiDAR constraints per node of the last compute_step_2, empty for a node that was not
    // optimized; exported to trajectory_metadata_N.csv
    std::vector<std::optional<LidarHessian>> lidar_hessians;

    // VQF magnetometer (only used when vqf_useMagnetometer is true)
    bool vqf_useMagnetometer = false; // use 9D mode (with magnetometer) instead of 6D
    double vqf_tauMag = 9.0; // magnetometer time constant [s]
    bool vqf_magDistRejectionEnabled = true; // magnetic disturbance detection & rejection
    double vqf_magCurrentTau = 0.05; // LP filter for current mag norm/dip [s]
    double vqf_magRefTau = 20.0; // adjustment time for mag reference [s]
    double vqf_magNormTh = 0.1; // relative threshold for mag field strength
    double vqf_magDipTh = 10.0; // threshold for mag dip angle [°]
    double vqf_magNewTime = 20.0; // time to accept new mag field [s]
    double vqf_magNewFirstTime = 5.0; // time to accept first mag field [s]
    double vqf_magNewMinGyr = 20.0; // min angular velocity for mag acceptance [°/s]
    double vqf_magMinUndisturbedTime = 0.5; // min undisturbed time [s]
    double vqf_magMaxRejectionTime = 60.0; // max full mag rejection duration [s]
    double vqf_magRejectionFactor = 2.0; // slowdown factor for heading correction

    // lidar odometry control
    bool use_motion_from_previous_step = true;
    // No usable IMU: predict each window's rotation and translation from the
    // previous window (constant velocity) instead of from the IMU orientation.
    bool lidar_only_odometry = false;
    // true: overwrite each window's point timestamps with evenly spaced times between its first and last node, in point
    // order; false: keep the lidar's own timestamps (better when its point rate is uneven, e.g. Hesai no-return sectors)
    bool use_uniform_point_timestamps = true;
    int nr_iter = 100;
    NDT::GridParameters in_out_params_indoor;
    NDT::GridParameters in_out_params_outdoor;
    double sliding_window_trajectory_length_threshold = 5.0;
    double max_distance_lidar = 70.0; // I am not processing data above dist distance in lidar odometry
    int threshold_initial_points = 10000;
    int threshold_nr_poses = 20;
    double convergence_delta_threshold = 1e-12; // convergence threshold for optimization
    double convergence_delta_threshold_outer_rgd = 1e-6;

    // lidar odometry debug info
    bool save_calibration_validation = false;
    int calibration_validation_points = 1000000;
    //! Save the points of every 100th worker as temp_point_cloud_<n>.laz in working_directory_preview
    bool save_preview_point_clouds = false;

    // consistency
    int num_constistency_iter = 10;
    bool use_mutliple_gaussian = false;

    // motion_model uncertainty
    double lidar_odometry_motion_model_x_1_sigma_m = 0.0005;
    double lidar_odometry_motion_model_y_1_sigma_m = 0.0005;
    double lidar_odometry_motion_model_z_1_sigma_m = 0.0005;

    double lidar_odometry_motion_model_om_1_sigma_deg = 0.01;
    double lidar_odometry_motion_model_fi_1_sigma_deg = 0.01;
    double lidar_odometry_motion_model_ka_1_sigma_deg = 0.01;

    double lm_factor_damping = 10;

    // motion_model first trajectory node prior uncertainty
    double lidar_odometry_motion_model_fix_origin_x_1_sigma_m = 0.000001;
    double lidar_odometry_motion_model_fix_origin_y_1_sigma_m = 0.000001;
    double lidar_odometry_motion_model_fix_origin_z_1_sigma_m = 0.000001;
    double lidar_odometry_motion_model_fix_origin_om_1_sigma_deg = 0.000001;
    double lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg = 0.000001;
    double lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg = 0.000001;

    // motion model correction (experimental --> not recommended yet)
    TaitBryanPose motion_model_correction;

    // robust lidar odometry control (experimental --> not recommended yet)
    bool use_robust_and_accurate_lidar_odometry = false;
    double distance_bucket = 0.2;
    double polar_angle_deg = 10.0;
    double azimutal_angle_deg = 10.0;
    int robust_and_accurate_lidar_odometry_iterations = 20;
    double distance_bucket_rigid_sf = 0.5;
    double polar_angle_deg_rigid_sf = 10.0;
    double azimutal_angle_deg_rigid_sf = 10.0;
    int robust_and_accurate_lidar_odometry_rigid_sf_iterations = 30;
    double max_distance_lidar_rigid_sf = 70.0;
    double rgd_sf_sigma_x_m = 0.001;
    double rgd_sf_sigma_y_m = 0.001;
    double rgd_sf_sigma_z_m = 0.001;
    double rgd_sf_sigma_om_deg = 0.01;
    double rgd_sf_sigma_fi_deg = 0.01;
    double rgd_sf_sigma_ka_deg = 0.01;

    // paths
    std::string current_output_dir = "";
    std::string working_directory_preview = "";
    std::string working_directory_cache = ""; // the per-run cache folder, set by load_data
    //! Cache location picked in the GUI; deliberately not a TOML parameter (HD_MAPPING_CACHE_DIR is the persistent one)
    std::optional<CacheChoice> session_cache_choice;

    // other
    Eigen::Affine3d m_g = Eigen::Affine3d::Identity();
    std::vector<Point3Di> initial_points;
    uint64_t initial_points_revision = 0; // GUI thread
    double consecutive_distance = 0.0;
    std::vector<Point3Di> reference_points;
    uint64_t reference_points_revision = 0; // GUI thread
    // NDTBucketMapType reference_buckets;
    double total_length_of_calculated_trajectory = 0.0;

    std::mutex mutex_buckets_indoor;
    NDTBucketMapType buckets_indoor;
    uint64_t buckets_indoor_revision = 0; // protected by mutex_buckets_indoor

    std::mutex mutex_buckets_outdoor;
    NDTBucketMapType buckets_outdoor;
    uint64_t buckets_outdoor_revision = 0; // protected by mutex_buckets_outdoor

#if WITH_GUI == 1
    ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
#endif

    bool use_removie_imu_bias_from_first_stationary_scan = false;
    Eigen::Vector3d estimated_gyro_bias_dps = Eigen::Vector3d::Zero(); // runtime: gyro bias in deg/s from stationary samples

    // IMU preintegration
    bool use_imu_preintegration = false;
    int imu_preintegration_method = 6; // 0=euler_body, 1=trapezoidal_body, 2=euler_gravity, 3=trapezoidal_gravity, 4=kalman, 5=euler_ahrs,
                                       // 6=trapezoidal_ahrs, 7=kalman_ahrs

    // ablation study
    bool ablation_study_use_planarity = false;
    bool ablation_study_use_norm = false;
    bool ablation_study_use_hierarchical_rgd = true;
    bool ablation_study_use_view_point_and_normal_vectors = true;
    bool ablation_study_use_threshold_outer_rgd = false;
    bool save_index_pose = false;
    bool ablation_study_use_anisotropic_weighting = true;
};

// Rotation from the LiDAR frame to the body frame from the mounting angles [deg].
// body <- lidar: R = Ry(pitch) * Rx(roll).
inline Eigen::Affine3d build_lidar_to_body(const LidarOdometryParams& p)
{
    const double r = p.angle_frame_roll_deg * M_PI / 180.0;
    const double q = p.angle_frame_pitch_deg * M_PI / 180.0;
    Eigen::Affine3d T = Eigen::Affine3d::Identity();
    T.linear() = (Eigen::AngleAxisd(q, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX())).toRotationMatrix();
    return T;
}

// Quaternion for imu_offset_q* from the same angles (identity when both are 0).
inline Eigen::Quaterniond build_imu_offset_from_frame_angles(const LidarOdometryParams& p)
{
    Eigen::Quaterniond q(build_lidar_to_body(p).linear());
    q.normalize();
    return q;
}

inline VQFParams buildVQFParams(const LidarOdometryParams& p)
{
    VQFParams vp;
    vp.tauAcc = p.vqf_tauAcc > 0.0 ? p.vqf_tauAcc : 3.0;
    vp.tauMag = p.vqf_tauMag;
#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
    vp.motionBiasEstEnabled = p.vqf_motionBiasEstEnabled;
#endif
    vp.restBiasEstEnabled = p.vqf_restBiasEstEnabled;
    vp.magDistRejectionEnabled = p.vqf_magDistRejectionEnabled;
    vp.biasSigmaInit = p.vqf_biasSigmaInit;
    vp.biasForgettingTime = p.vqf_biasForgettingTime;
    vp.biasClip = p.vqf_biasClip;
#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
    vp.biasSigmaMotion = p.vqf_biasSigmaMotion;
    vp.biasVerticalForgettingFactor = p.vqf_biasVerticalForgettingFactor;
#endif
    vp.biasSigmaRest = p.vqf_biasSigmaRest;
    vp.restMinT = p.vqf_restMinT;
    vp.restFilterTau = p.vqf_restFilterTau;
    vp.restThGyr = p.vqf_restThGyr;
    vp.restThAcc = p.vqf_restThAcc;
    vp.magCurrentTau = p.vqf_magCurrentTau;
    vp.magRefTau = p.vqf_magRefTau;
    vp.magNormTh = p.vqf_magNormTh;
    vp.magDipTh = p.vqf_magDipTh;
    vp.magNewTime = p.vqf_magNewTime;
    vp.magNewFirstTime = p.vqf_magNewFirstTime;
    vp.magNewMinGyr = p.vqf_magNewMinGyr;
    vp.magMinUndisturbedTime = p.vqf_magMinUndisturbedTime;
    vp.magMaxRejectionTime = p.vqf_magMaxRejectionTime;
    vp.magRejectionFactor = p.vqf_magRejectionFactor;
    return vp;
}

// this function reduces number of points by preserving only first point for each bucket {bucket_x, bucket_y, bucket_z}
std::vector<Point3Di> decimate(const std::vector<Point3Di>& points, double bucket_x, double bucket_y, double bucket_z);

/**
 * @brief Which points decimate() keeps.
 * @param points points to decimate
 * @param bucket_x bucket size along x
 * @param bucket_y bucket size along y
 * @param bucket_z bucket size along z
 * @return indices into @p points of the kept points, in the order decimate() returns them
 */
std::vector<uint32_t> decimate_indices(const std::vector<Point3Di>& points, double bucket_x, double bucket_y, double bucket_z);

// this function updates each bucket (mean value, covariance) in regular grid decomposition
void update_rgd(
    const NDT::GridParameters& rgd_params,
    NDTBucketMapType& buckets,
    const std::vector<Point3Di>& points_global,
    const Eigen::Vector3d& viewport = Eigen::Vector3d(0, 0, 0),
    size_t* lookup_count = nullptr);

// Statistics for bucket lookups (used for performance analysis)
struct LookupStats
{
    size_t indoor_lookups = 0;
    size_t outdoor_lookups = 0;
};

// The indoor/outdoor buckets one point of the chunk falls in at the current poses (null: none, or out of range).
// Looked up again in each optimization iteration only when the bucket key changed: the maps do not change while a
// chunk is optimized.
struct PointBuckets
{
    const NDT::Bucket* indoor = nullptr;
    const NDT::Bucket* outdoor = nullptr;
    uint64_t key_indoor = ~0ull; // keys of the last lookup (~0: none)
    uint64_t key_outdoor = ~0ull;
    int nv_bin_indoor = -1; // normal-vector histogram bins of those buckets (-1: none)
    int nv_bin_outdoor = -1;
};

//! Number of bins of normal_vector_bucket_index().
constexpr size_t NORMAL_VECTOR_BUCKET_COUNT = 101 * 101 * 101;

// Bin of a unit normal vector (each component in (-1, 1)) in the normal-vector histogram used for anisotropic
// weighting: a 101 x 101 x 101 grid with cells 0.02 wide on each axis, each component binned on its own.
inline int normal_vector_bucket_index(double x, double y, double z)
{
    const int ix = static_cast<int>(std::floor((x + 1.0) * 0.5 * 100.0));
    const int iy = static_cast<int>(std::floor((y + 1.0) * 0.5 * 100.0));
    const int iz = static_cast<int>(std::floor((z + 1.0) * 0.5 * 100.0));
    return ix + iy * 101 + iz * 101 * 101;
}

// hierarchical version: updates both indoor and outdoor, then links buckets
void update_rgd_hierarchy(
    const NDT::GridParameters& rgd_params_indoor,
    NDTBucketMapType& buckets_indoor,
    const std::vector<Point3Di>& points_global,
    const Eigen::Vector3d& viewport,
    const NDT::GridParameters& rgd_params_outdoor,
    NDTBucketMapType& buckets_outdoor,
    LookupStats& stats);

// the same two with the ray-cast decision (upstream: buffer size < 100000) made by the caller
void update_rgd_ray(
    const NDT::GridParameters& rgd_params,
    NDTBucketMapType& buckets,
    const std::vector<Point3Di>& points_global,
    const Eigen::Vector3d& viewport,
    size_t* lookup_count,
    bool ray_cast);
void update_rgd_hierarchy_ray(
    const NDT::GridParameters& rgd_params_indoor,
    NDTBucketMapType& buckets_indoor,
    const std::vector<Point3Di>& points_global,
    const Eigen::Vector3d& viewport,
    const NDT::GridParameters& rgd_params_outdoor,
    NDTBucketMapType& buckets_outdoor,
    LookupStats& stats,
    bool ray_cast);

void update_rgd_spherical_coordinates(
    const NDT::GridParameters& rgd_params,
    NDTBucketMapType& buckets,
    const std::vector<Point3Di>& points_global,
    const std::vector<Eigen::Vector3d>& points_global_spherical);

//! This function load inertial measurement unit data.
//! This function expects a file with the following format:
//! timestamp angular_velocity_x angular_velocity_y angular_velocity_z linear_acceleration_x linear_acceleration_y linear_acceleration_z
//! imu_id
//! @note imu_id is an optional column, if not present, it is assumed that all data comes from the same IMU.
//! @param imu_file - path to file with IMU data
//! @param imuToUse - id number of IMU to use, the same index as in pointcloud return by @ref load_point_cloud
//! @return vector of tuples (std::pair<timestamp, timestampUnix>, angular_velocity, linear_acceleration)
std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>> load_imu(const std::string& imu_file, int imuToUse);

//! Averages IMU samples over consecutive time bins of 1 / target_rate_hz seconds, counted from the first sample.
//! Each non-empty bin becomes one sample with the mean angular velocity and acceleration, stamped with the timestamps
//! (both clocks) of the bin's last sample, as step 1 applies a reading over the interval that ends at its timestamp.
//! @param imu - samples sorted by timestamp, as returned by @ref load_imu
//! @param target_rate_hz - output rate [Hz]; <= 0 returns @p imu unchanged
//! @return averaged samples, sorted by timestamp
std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>> average_imu_to_rate(
    const std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>>& imu, double target_rate_hz);

//! Rotates every IMU reading (angular velocity and acceleration) into another frame: v_lidar = imu_to_lidar * v_imu.
//! @param imu - samples, rotated in place; timestamps are unchanged
//! @param imu_to_lidar - rotation from the IMU frame to the lidar frame; normalized before use, must not be zero
void rotate_imu(
    std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>>& imu, const Eigen::Quaterniond& imu_to_lidar);

//! This function load point cloud from LAS/LAZ file.
//! Optionally it can apply extrinsic calibration to each point.
//! The calibration is stored in a map, where key is laser scanner id.
//! The id of the laser scanner is stored in LAS/LAZ file as `user_data` field.
//! @param lazFile - path to file with point cloud
//! @param ommit_points_with_timestamp_equals_zero - if true, points with timestamp == 0 will be omited
//! @param filter_threshold_xy - threshold for filtering points in xy plane
//! @param calibrations - map of calibrations for each scanner key is scanner id.
//! @param rings - if not null, receives each returned point's laser ring, read from the
//! uint16 LAS extra-bytes attribute "ring" (0 for every point when the file has none)
//! @param keep_every - only every keep_every-th point record of the file is considered, the others are skipped
//! before any other filter; 1 keeps all
//! @param throw_on_read_error - throw std::ios_base::failure instead of returning a partial cloud on a LASzip point read error
//! @return vector of points of @ref Point3Di type
std::vector<Point3Di> load_point_cloud(
    const std::string& lazFile,
    bool ommit_points_with_timestamp_equals_zero,
    double filter_threshold_xy_inner,
    double filter_threshold_xy_outer,
    const std::unordered_map<int, Eigen::Affine3d>& calibrations,
    std::vector<uint16_t>* rings = nullptr,
    size_t keep_every = 1,
    bool throw_on_read_error = false);

//! A stretch of time without LiDAR points, in seconds.
struct LidarGap
{
    double start;
    double length;
};

//! Finds gaps in LiDAR data, e.g. a recording damaged by a hardware/firmware fault or by copying.
//! @param points - points sorted by timestamp, as returned by @ref load_point_cloud after sorting
//! @param min_gap_s - smallest gap to report, in seconds
//! @return gaps longer than min_gap_s between consecutive points, in time order
std::vector<LidarGap> find_lidar_gaps(const std::vector<Point3Di>& points, double min_gap_s);

//! A node of compute_step_1: the poses [begin, end) of the trajectory.
struct NodeRange
{
    size_t begin = 0;
    size_t end = 0;
    int segment = -1; //!< index of the stretch at rest this node belongs to, -1 for an ordinary chunk
};

//! Splits a trajectory into nodes of chunk_size poses (a remainder shorter than chunk_size is dropped). A stretch at
//! rest is handled if it lasts at least min_duration_s after the first pose and at least two chunks lie entirely
//! inside it: those chunks become one node when merge is set, and stay chunks marked with the stretch otherwise.
//! @param pose_times - pose timestamps [s], ascending
//! @param rest_segments - [start, end] times [s] at rest, ascending and not overlapping
std::vector<NodeRange> plan_nodes(
    const std::vector<double>& pose_times,
    size_t chunk_size,
    const std::vector<std::pair<double, double>>& rest_segments,
    double min_duration_s,
    bool merge);

//! End of the time window whose points go to a node: the first pose after the node, so that consecutive nodes leave no
//! points between them. Where there is no pose after the node, or it comes more than max_gap_s after the node's last
//! pose (a gap in the IMU data), the window ends at the node's last pose.
//! @param pose_times - pose timestamps [s], ascending
double node_points_end_time(const std::vector<double>& pose_times, const NodeRange& node, double max_gap_s);

bool save_poses(const std::string& file_name, const std::vector<Eigen::Affine3d>& m_poses, const std::vector<std::string>& filenames);

fs::path get_next_result_path(const std::string& working_directory);

//! Per-chunk, per-pose sums of the normal equations in optimize_lidar_odometry, and their solver. The caller keeps one
//! per run: its memory is reused from one iteration to the next and is never shared between two runs.
struct LidarOdometryHessianChunks
{
    std::vector<PointToPointSums> sums;
    std::vector<PointToPointSums> pose_sums; //!< sums of all chunks, per pose
    std::vector<Eigen::Affine3d> sums_trajectory; //!< the poses that the sums were computed at
    bool sums_use_outdoor = false;
    //! Set by the caller: a point's bucket is not the one of the previous call, so no sums can be kept.
    bool buckets_changed = true;
    //! Normal-vector histograms (anisotropic weighting): points per bin in the current node, all zero between nodes.
    std::vector<double> table_buckets_nv_indoor;
    std::vector<double> table_buckets_nv_outdoor;
    PoseChainSolver solver;
};

// this function performs main LiDAR odometry calculations
void optimize_lidar_odometry(
    std::vector<Point3Di>& intermediate_points,
    const std::vector<PointBuckets>& point_buckets,
    std::vector<Eigen::Affine3d>& intermediate_trajectory,
    std::vector<Eigen::Affine3d>& intermediate_trajectory_motion_model,
    bool useMultithread,
    double& delta,
    double lm_factor,
    TaitBryanPose motion_model_correction,
    double lidar_odometry_motion_model_x_1_sigma_m,
    double lidar_odometry_motion_model_y_1_sigma_m,
    double lidar_odometry_motion_model_z_1_sigma_m,
    double lidar_odometry_motion_model_om_1_sigma_deg,
    double lidar_odometry_motion_model_fi_1_sigma_deg,
    double lidar_odometry_motion_model_ka_1_sigma_deg,
    double lidar_odometry_motion_model_fix_origin_x_1_sigma_m,
    double lidar_odometry_motion_model_fix_origin_y_1_sigma_m,
    double lidar_odometry_motion_model_fix_origin_z_1_sigma_m,
    double lidar_odometry_motion_model_fix_origin_om_1_sigma_deg,
    double lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg,
    double lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg,
    bool ablation_study_use_planarity,
    bool ablation_study_use_norm,
    bool ablation_study_use_view_point_and_normal_vectors,
    bool ablation_study_use_anisotropic_weighting,
    const bool& ablation_study_use_threshold_outer_rgd,
    const double& convergence_result,
    const double& convergence_delta_threshold_outer_rgd,
    LidarOdometryHessianChunks& hessian_chunks);

void optimize_sf2(
    std::vector<Point3Di>& intermediate_points,
    std::vector<Point3Di>& intermediate_points_sf,
    std::vector<Eigen::Affine3d>& intermediate_trajectory,
    const std::vector<Eigen::Affine3d>& intermediate_trajectory_motion_model,
    NDT::GridParameters& rgd_params,
    bool useMultithread,
    double wx,
    double wy,
    double wz,
    double wom,
    double wfi,
    double wka);

// this function registers initial point cloud to geoferenced point cloud
void align_to_reference(
    NDT::GridParameters& rgd_params, std::vector<Point3Di>& initial_points, Eigen::Affine3d& m_g, NDTBucketMapType& buckets);

// this function apply correction to pitch and roll
// void fix_ptch_roll(std::vector<WorkerData> &worker_data);

bool initialize_lidar_odometry(
    std::vector<WorkerData>& worker_data,
    LidarOdometryParams& params,
    double& ts_failure,
    std::atomic<float>& loProgress,
    const std::atomic<bool>& pause,
    bool debugMsg,
    LookupStats& lookup_stats);

bool process_worker_step_1(
    WorkerData& worker_data,
    const WorkerData& prev_worker_data,
    const WorkerData& prev_prev_worker_data,
    LidarOdometryParams& params,
    const std::atomic<bool>& pause,
    int i,
    bool debug,
    LookupStats& lookup_stats,
    bool debugMsg,
    int64_t& total_iterations,
    double& total_optimization_time_seconds,
    double& acc_distance,
    size_t worker_data_size,
    std::atomic<float>& loProgress,
    double& ts_failure);

bool process_worker_step_2(
    WorkerData& worker_data,
    const WorkerData& prev_worker_data,
    const WorkerData& prev_prev_worker_data,
    LidarOdometryParams& params,
    const std::atomic<bool>& pause,
    int i,
    bool debug,
    LookupStats& lookup_stats,
    bool debugMsg,
    int64_t& total_iterations,
    double& total_optimization_time_seconds,
    double& acc_distance,
    size_t worker_data_size,
    std::atomic<float>& loProgress,
    double& ts_failure,
    std::vector<Point3Di>& intermediate_points);

bool process_worker_step_lidar_odometry_core(
    WorkerData& worker_data,
    const WorkerData& prev_worker_data,
    const WorkerData& prev_prev_worker_data,
    LidarOdometryParams& params,
    const std::atomic<bool>& pause,
    int i,
    bool debug,
    LookupStats& lookup_stats,
    bool debugMsg,
    int64_t& total_iterations,
    double& total_optimization_time_seconds,
    double& acc_distance,
    size_t worker_data_size,
    std::atomic<float>& loProgress,
    double& ts_failure,
    std::vector<Point3Di>& intermediate_points,
    int& iter_end,
    double& delta,
    double& lm_factor,
    LidarOdometryHessianChunks& hessian_chunks);

//! last_map_update_pose: the run's pose of the last hierarchical map update; empty at the start of a run
bool process_worker_step_update_rgd_after(
    double& acc_distance,
    LidarOdometryParams& params,
    std::vector<Point3Di>& points_global,
    WorkerData& worker_data,
    LookupStats& lookup_stats,
    std::vector<Point3Di>& intermediate_points,
    std::optional<Eigen::Affine3d>& last_map_update_pose);

// parked is true while the run waits on pause between workers: it then touches no file until resumed
bool compute_step_2(
    std::vector<WorkerData>& worker_data,
    LidarOdometryParams& params,
    double& ts_failure,
    std::atomic<float>& loProgress,
    const std::atomic<bool>& pause,
    bool debugMsg,
    std::atomic<bool>& parked);

// for reconstructing worker data from step 1 output
bool loadLaz(
    const std::string& filename,
    std::vector<Point3Di>& points_out,
    const std::vector<int>& index_poses_i,
    const std::vector<Eigen::Affine3d>& intermediate_trajectory,
    const Eigen::Affine3d& inverse_pose);
bool load_poses(const fs::path& poses_file, std::vector<Eigen::Affine3d>& out_poses);
bool load_trajectory_csv(
    const std::string& filename,
    const Eigen::Affine3d& m_pose,
    std::vector<std::pair<double, double>>& intermediate_trajectory_timestamps,
    std::vector<Eigen::Affine3d>& intermediate_trajectory,
    std::vector<Eigen::Vector3d>& imu_om_fi_ka);
bool load_point_sizes(const std::filesystem::path& path, std::vector<int>& vector);
bool load_index_poses(const std::filesystem::path& path, std::vector<std::vector<int>>& index_poses_out);
bool load_worker_data_from_results(const fs::path& session_file, std::vector<WorkerData>& worker_data_out);

//! This namespace contains functions for loading calibration file (.json/.mjc and .sn).
//!
//! Calibration file is a json file with the following format:
//!{```json
//!    "calibration": {
//!      "47MDL9T0020193": {
//!        "identity" : "true"
//!      },
//!      "47MDL9S0020300":
//!          {
//!            "order" : "ROW",
//!            "inverted" : "TRUE",
//!            "data":[
//!             0.999824, 0.00466397, -0.0181595, -0.00425984,
//!             -0.0181478, -0.00254457, -0.999832, -0.151599,
//!              -0.0047094,0.999986, -0.00245948, -0.146408,
//!              0, 0, 0, 1
//!            ]
//!          }
//!    },
//!                    "imuToUse": "47MDL9T0020193"
//!}```
//! Json object `calibration` contains a map of calibration for each sensor.
//! The key of the map is serial number of the sensor.
//! The value is a json object with the following fields:
//! - `identity` - if true, the calibration is identity matrix
//!  - `order` - order of the matrix, can be `ROW` or `COLUMN`
//!  - `inverted` - if true, the calibration matrix is inverted
//!  - `data` - calibration matrix in given order
//! Json object `imuToUse` contains serial number of the sensor to use for IMU.
//! The JSON file contains mapping from sensor id to serial number to calibration.
//! The sensor id is the id of the point in LAS/LAZ file.
//!
//! The MANDEYE_CONTROLLER saves the sensor id in `user_data` field of LAZ file,
//! and also saves the serial number of the sensors in .sn file.
//! The .sn file is a text file with the following format:
//! ```text
//! 0 47MDL9T0020193
//! 1 47MDL9S0020300
//! ```
//! The first column is sensor id, the second column is serial number.
//! It is a mapping from lidarid (used in LAZ file) to serial number.
//! Those two files allows to apply calibration to each point in LAZ file.
namespace MLvxCalib
{
    //! Parse the calibration file and return a map from sensor id to serial number.
    //! Sensor id is the id of the point in laz file.
    //! Serial number is the serial number of the Livox.
    //! @param filename calibration file
    //! @return map of serial number, where key is sensor id.
    std::unordered_map<int, std::string> GetIdToSnMapping(const std::string& filename);

    //! Parse the calibration file and return a map from serial number to calibration.
    //! @param filename calibration file
    //! @return map of extrinsic calibration, where key is serial number of the lidar.
    std::unordered_map<std::string, Eigen::Affine3d> GetCalibrationFromFile(const std::string& filename);

    //! Parse the calibration file and return a serial number of the Livox to use for IMU.
    //! @param filename calibration file
    //! @return serial number of the Livox to use for IMU
    std::string GetImuSnToUse(const std::string& filename);

    //! Combine the id to serial number mapping and the calibration into a single map.
    //! The single map is from sensor id to calibration.
    //! @param idToSn mapping from serial number to Id number in pointcloud or IMU CSV
    //! @param calibration map of extrinsic calibration, where key is serial number of the lidar.
    //! @return map from sensor id to extrinsic calibration
    std::unordered_map<int, Eigen::Affine3d> CombineIntoCalibration(
        const std::unordered_map<int, std::string>& idToSn, const std::unordered_map<std::string, Eigen::Affine3d>& calibration);
    //! Get the id of the IMU to use.
    //! @param idToSn mapping from serial number to Id number in pointcloud or IMU CSV
    //! @param snToUse serial number of the Livox to use for IMU
    //! @return id of the IMU to use
    int GetImuIdToUse(const std::unordered_map<int, std::string>& idToSn, const std::string& snToUse);
} // namespace MLvxCalib

//! One consistency iteration; false with @p error set when a node cache file cannot be read (trajectory not changed).
bool Consistency(std::vector<WorkerData>& worker_data, const LidarOdometryParams& params, std::string& error);
//! As Consistency, with multiple Gaussians per bucket.
bool Consistency2(std::vector<WorkerData>& worker_data, const LidarOdometryParams& params, std::string& error);
