#include "lidar_odometry.h"
#include "hdmapping_profiler.hpp"
#include "laz_csv_source.h"
#include "raw_cloud_loader.h"
#include "tbb/tbb.h"
#include <mutex>

#include <Core/imu_rest_detection.h>
#include <Core/system_info.hpp>
#include <Core/trajectory_metadata.h>
#include <Fusion.h>
#include <HDMapping/ConsoleProgress.h>
#include <HDMapping/SessionPaths.h>
#if defined(__GLIBC__)
#include <malloc.h>
#endif

#include <functional>
#include <numeric>

namespace fs = std::filesystem;

// One metadata lookup per completed cache file, never per point or per rendered frame.
template<typename T>
static bool save_cache_data(LidarOdometryParams& params, const std::string& path, const std::vector<T>& points)
{
    const auto start = RunReport::Clock::now();
    if (!save_vector_data(path, points))
    {
        if (params.run_report)
            params.run_report->fail("Cache write failed: " + path);
        return false;
    }
    if (params.run_report)
        return params.run_report->cacheFile(
            path,
            std::chrono::duration<double>(RunReport::Clock::now() - start).count(),
            "initial",
            points.size() * (std::is_trivially_copyable_v<T> ? sizeof(T) : sizeof(Point3DiDisk)));
    return true;
}

//! Prints why Step 1 stopped and records it in the run report, whose errors the GUI shows. Returns false.
static bool step_1_failed(const LidarOdometryParams& params, const std::string& reason)
{
    std::cerr << reason << std::endl;
    if (params.run_report)
        params.run_report->fail(reason);
    return false;
}

// Applies the LiDAR->body extrinsic to every point.
static void apply_lidar_extrinsic(std::vector<Point3Di>& points, const Eigen::Affine3d& T_lidar_to_body)
{
    for (auto& p : points)
        p.point = T_lidar_to_body * p.point;
}

// Estimates the LiDAR frame roll/pitch [deg] from the accelerometer of the first
// rest_s seconds of imu_data (assumed still and level). Returns false if too few samples.
static bool estimate_frame_angles_from_rest(const Imu& imu_data, double rest_s, int min_samples, double& roll_deg, double& pitch_deg)
{
    if (imu_data.empty())
        return false;
    const double t0 = std::get<0>(imu_data.front()).first;
    double sax = 0.0, say = 0.0, saz = 0.0;
    int n = 0;
    for (const auto& [tp, gyr, acc] : imu_data)
    {
        if (tp.first > t0 + rest_s)
            break;
        sax += acc.x();
        say += acc.y();
        saz += acc.z();
        n++;
    }
    if (n < min_samples)
        return false;
    const double ax = sax / n, ay = say / n, az = saz / n;
    // acc at rest = R_lidar_to_body^T * (0,0,g) -> roll/pitch of the frame
    roll_deg = std::atan2(ay, az) * 180.0 / M_PI;
    pitch_deg = std::atan2(-ax, std::sqrt(ay * ay + az * az)) * 180.0 / M_PI;
    return true;
}

//! Runs the IMU rest detection over the whole trajectory: the [start, end] LiDAR-clock times [s] at rest.
static std::vector<std::pair<double, double>> detect_stationary_segments(const Trajectory& trajectory, const LidarOdometryParams& params)
{
    if (trajectory.size() < 2)
        return {};
    const double t0 = trajectory.begin()->first;
    const double t1 = trajectory.rbegin()->first;
    const double avg_dt = t1 > t0 ? (t1 - t0) / static_cast<double>(trajectory.size() - 1) : 1.0 / 200.0;

    ImuRestDetector::Params rest_params;
    rest_params.rest_min_t = params.stationary_rest_min_t;
    rest_params.rest_th_acc_m_s2 = params.stationary_rest_th_acc;
    ImuRestDetector detector(rest_params, avg_dt);
    for (const auto& [time, pose_tuple] : trajectory)
    {
        const RawIMUData& imu = std::get<2>(pose_tuple);
        detector.update(time, imu.guroscopes, imu.accelerometers);
    }
    return detector.finish();
}

static void release_freed_heap()
{
#if defined(__GLIBC__)
    malloc_trim(0); // a freed cloud of ~20 MB sits below glibc's grown mmap threshold and stays in the heap otherwise
#endif
}

static void write_calibration_validation(const fs::path& wdp, const std::vector<Point3Di>& data, const LidarOdometryParams& params)
{
    if (!fs::exists(wdp))
    {
        std::cout << "Creating folder: " << wdp << "\n";
        fs::create_directory(wdp);
    }

    fs::path outFile = wdp / "calibrationValidation.asc";
    std::ofstream testPointcloud(outFile);
    if (!testPointcloud)
        std::cerr << "Failed to open file: " << outFile << "\n";
    else
        for (size_t j = 0; j < std::min(data.size(), (size_t)params.calibration_validation_points); ++j)
        {
            const auto& p = data[j];
            testPointcloud << p.point.x() << "\t" << p.point.y() << "\t" << p.point.z() << "\t" << p.intensity << "\t" << (int)p.lidarid
                           << "\n";
        }
}

// Gaps in the LiDAR data longer than this are reported: odometry can fail on them, which then looks like a SLAM problem
static constexpr double kLidarGapWarningS = 0.05;

// Warns about gaps inside each file and between consecutive files (t_first/t_last are 0 for a file without
// points). Files before first_file are skipped, as their points are never used.
static void report_lidar_gaps(
    const std::vector<std::string>& files,
    size_t first_file,
    const std::vector<std::vector<LidarGap>>& gaps_in_file,
    const std::vector<double>& t_first,
    const std::vector<double>& t_last)
{
    std::vector<std::string> lines;
    auto add_line = [&lines](const LidarGap& gap, const std::string& where)
    {
        std::ostringstream line;
        line << std::fixed << std::setprecision(0) << gap.length * 1000.0 << " ms at t=" << std::setprecision(3) << gap.start << " s ("
             << where << ")";
        lines.push_back(line.str());
    };

    double previous_last = 0.0;
    std::string previous_name;
    for (size_t i = first_file; i < gaps_in_file.size(); i++)
    {
        if (t_first[i] == 0.0 && t_last[i] == 0.0)
            continue;

        const std::string name = fs::path(files[i]).filename().string();
        if (!previous_name.empty() && t_first[i] - previous_last > kLidarGapWarningS)
            add_line({ previous_last, t_first[i] - previous_last }, "between " + previous_name + " and " + name);
        for (const auto& gap : gaps_in_file[i])
            add_line(gap, "in " + name);

        previous_last = t_last[i];
        previous_name = name;
    }

    if (lines.empty())
        return;

    constexpr size_t kMaxLines = 10;
    std::cerr << "WARNING: " << lines.size() << " gap(s) longer than " << kLidarGapWarningS * 1000.0
              << " ms in the LiDAR data, odometry may fail around them (damaged or incomplete recording?):\n";
    for (size_t i = 0; i < std::min(lines.size(), kMaxLines); i++)
        std::cerr << "WARNING:   " << lines[i] << "\n";
    if (lines.size() > kMaxLines)
        std::cerr << "WARNING:   ... and " << lines.size() - kMaxLines << " more\n";
}

// The body of load_data shared by every RecordingSource; the caller has set up the run report and the timing scope.
static bool load_from_source(
    const std::shared_ptr<RecordingSource>& source,
    LidarOdometryParams& params,
    std::vector<std::vector<Point3Di>>& pointsPerFile,
    Imu& imu_data,
    InputFileSpans& fileSpans)
try
{
    const fs::path working_directory = source->workingDirectory();
    imu_data.clear(); // the sources append; a second run in the same process must not keep the previous recording's samples
    LoadProgress* progress = params.load_progress.get();
    if (progress)
    {
        progress->imu = 0.0;
        progress->chunks_done = 0;
        progress->chunks_total = 0;
    }
    // a long read (a compressed bag) logs its progress in per mille, so the console shows it is still going
    constexpr uint64_t kImuSteps = 1000;
    ConsoleProgress imu_console("IMU data", kImuSteps);
    source->loadImu(
        imu_data,
        fileSpans.imu,
        [&](double fraction)
        {
            if (progress)
                progress->imu = fraction;
            imu_console.update(static_cast<uint64_t>(fraction * kImuSteps));
        });
    if (progress)
        progress->imu = 1.0;
    std::cout << "IMU samples: " << imu_data.size() << std::endl;

    // Sort once after merging
    std::sort(
        imu_data.begin(),
        imu_data.end(),
        [](const auto& a, const auto& b)
        {
            return std::get<0>(a).first < std::get<0>(b).first;
        });

    // --- Auto frame angles from the initial rest (IMU still in LiDAR frame here)
    if (params.angle_frame_auto)
    {
        double roll_deg = 0.0, pitch_deg = 0.0;
        if (estimate_frame_angles_from_rest(
                imu_data, params.angle_frame_auto_rest_s, params.angle_frame_auto_min_samples, roll_deg, pitch_deg))
        {
            params.angle_frame_roll_deg = roll_deg;
            params.angle_frame_pitch_deg = pitch_deg;
            std::cout << "Auto frame angles from rest: roll=" << roll_deg << " pitch=" << pitch_deg << " deg\n";
        }
        else
        {
            std::cerr << "Auto frame angles: not enough rest samples in the first " << params.angle_frame_auto_rest_s
                      << " s, keeping configured values\n";
        }
    }

    // Always derive imu_offset_q* from the frame angles (identity when both are 0),
    // so a previous run's offset cannot linger.
    {
        const Eigen::Quaterniond q = build_imu_offset_from_frame_angles(params);
        params.imu_offset_qw = q.w();
        params.imu_offset_qx = q.x();
        params.imu_offset_qy = q.y();
        params.imu_offset_qz = q.z();
    }

    if (params.imu_offset_qw != 1.0 || params.imu_offset_qx != 0.0 || params.imu_offset_qy != 0.0 || params.imu_offset_qz != 0.0)
    {
        const Eigen::Quaterniond imu_offset(params.imu_offset_qw, params.imu_offset_qx, params.imu_offset_qy, params.imu_offset_qz);
        if (imu_offset.norm() < 1e-9)
        {
            std::cerr << "imu_offset quaternion (w x y z) is zero, it must describe a rotation\n";
            return false;
        }
        rotate_imu(imu_data, imu_offset);
        std::cout << "IMU readings rotated by offset quaternion (w x y z): " << params.imu_offset_qw << " " << params.imu_offset_qx << " "
                  << params.imu_offset_qy << " " << params.imu_offset_qz << "\n";
    }

    if (params.imu_target_rate_hz > 0.0)
    {
        const size_t samples_before = imu_data.size();
        imu_data = average_imu_to_rate(imu_data, params.imu_target_rate_hz);
        std::cout << "IMU averaged to " << params.imu_target_rate_hz << " Hz: " << samples_before << " -> " << imu_data.size()
                  << " samples\n";
    }

    // The IMU timestamps are already sorted; publishing their span needs no point-cloud reads or extra scan.
    if (params.run_report && !imu_data.empty())
        params.run_report->setRecordingSpan(std::get<0>(imu_data.front()).first, std::get<0>(imu_data.back()).first);

    const size_t minSize = source->chunkCount();
    std::cout << "Loading point clouds (" << minSize << " files)..\n";
    std::cout << "total   - filter = kept\n-----------------------\n";

    pointsPerFile.resize(minSize);
    // the first file's points are dropped unless params.skip_first_file is off
    const size_t firstUsedFile = params.skip_first_file ? 1 : 0;

    std::atomic<size_t> chunks_done{ 0 };
    const ConsoleProgress chunks_console("Point clouds", minSize);
    const auto chunk_loaded = [&](size_t i)
    {
        const size_t done = ++chunks_done;
        if (progress)
            progress->chunks_done = done;
        spdlog::info("{} loaded ({})", source->chunkName(i), chunks_console.status(done));
    };

    // --- Working directories

    fs::path wdp = working_directory / "preview";
    params.working_directory_preview = wdp.string();
    const CacheLocation cache = current_cache_location(working_directory, params.session_cache_choice);
    params.working_directory_cache = new_run_cache_folder(cache, working_directory).string();
    if (params.run_report && cache.kind != CacheKind::DataFolder)
        params.run_report->addVolume(cache.base, "cache");

    std::vector<std::string> names(minSize);
    for (size_t i = 0; i < minSize; ++i)
        names[i] = source->chunkName(i);

    PointFilter filter;
    filter.omit_timestamp_zero = true;
    filter.xy_inner = params.filter_threshold_xy_inner;
    filter.xy_outer = params.filter_threshold_xy_outer;

    const Eigen::Affine3d T_lidar_to_body = build_lidar_to_body(params);
    const bool has_extrinsic = !T_lidar_to_body.matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12);

    params.raw_cloud_loader.reset();
    if (params.lazy_load_raw_clouds)
    {
        params.raw_cloud_loader = std::make_shared<RawCloudLoader>();
        auto& L = *params.raw_cloud_loader;
        // a reload (the GUI opening another folder) must not keep the previous session's clouds
        std::vector<std::vector<Point3Di>>(minSize).swap(pointsPerFile);
        L.source = source;
        L.filter = filter;
        L.stamp.assign(minSize, ChunkStamp{});
        L.t_first.assign(minSize, 0.0);
        L.t_last.assign(minSize, 0.0);
        L.n.assign(minSize, 0);
        L.loaded.assign(minSize, 0);
        L.done.assign(minSize, 0);
        L.extrinsic = T_lidar_to_body;
        L.has_extrinsic = has_extrinsic;
        std::vector<std::vector<LidarGap>> gaps_in_file(minSize);
        // a skipped file's cloud is never read: it counts as done
        chunks_done = std::min(firstUsedFile, minSize);
        if (progress)
            progress->chunks_total = minSize;
        tbb::parallel_for(
            std::min(firstUsedFile, minSize), // a skipped file's cloud is never used
            minSize,
            [&](size_t i)
            {
                auto data = source->loadPoints(i, filter);
                if (has_extrinsic)
                    apply_lidar_extrinsic(data, T_lidar_to_body);
                chunk_loaded(i);
                // after the read: a cloud drive may report other metadata once it has downloaded the file
                L.stamp[i] = source->stamp(i);
                L.n[i] = data.size();
                if (!data.empty())
                {
                    L.t_first[i] = data.front().timestamp;
                    L.t_last[i] = data.back().timestamp;
                }
                gaps_in_file[i] = find_lidar_gaps(data, kLidarGapWarningS);
            });
        report_lidar_gaps(names, firstUsedFile, gaps_in_file, L.t_first, L.t_last);
        for (size_t i = 0; i < minSize; ++i)
            fileSpans.laz.push_back({ names[i], L.t_first[i], L.t_last[i], L.n[i] });
        if (params.save_calibration_validation && minSize > 0) // as the eager load: the first file, then dropped
            write_calibration_validation(wdp, source->loadPoints(0, filter), params);
        size_t totalPoints = 0;
        for (auto k : L.n)
            totalPoints += k;
        std::cout << "TOTAL: " << totalPoints << " (lazy: ranges recorded, clouds loaded on demand)\n..loading finished.\n\n";
        return true;
    }

    // --- Parallel load of LAZ files
    std::vector<std::vector<LidarGap>> gaps_in_file(minSize);
    std::vector<double> t_first(minSize, 0.0);
    std::vector<double> t_last(minSize, 0.0);
    if (progress)
        progress->chunks_total = minSize;
    tbb::parallel_for(
        size_t(0),
        minSize,
        [&](size_t i)
        {
            auto data = source->loadPoints(i, filter);
            if (has_extrinsic)
                apply_lidar_extrinsic(data, T_lidar_to_body);
            chunk_loaded(i);

            // Optional calibration validation (first file only)
            if ((i == 0) && params.save_calibration_validation)
                write_calibration_validation(wdp, data, params);

            if (!data.empty())
            {
                t_first[i] = data.front().timestamp;
                t_last[i] = data.back().timestamp;
            }
            gaps_in_file[i] = find_lidar_gaps(data, kLidarGapWarningS);

            // Store results
            pointsPerFile[i] = std::move(data);
        });
    report_lidar_gaps(names, firstUsedFile, gaps_in_file, t_first, t_last);
    for (size_t i = 0; i < minSize; ++i)
        fileSpans.laz.push_back({ names[i], t_first[i], t_last[i], pointsPerFile[i].size() });

    if (params.skip_first_file && pointsPerFile.size() > 0)
        pointsPerFile.front().clear();

    // --- Summary
    size_t totalPoints = 0;
    for (const auto& pp : pointsPerFile)
        totalPoints += pp.size();

    std::cout << "TOTAL: " << totalPoints << "\n..loading finished.\n\n";
    return true;
} catch (const std::ios_base::failure& e)
{
    return step_1_failed(params, e.what());
}

bool load_data(
    std::vector<std::string>& input_file_names,
    LidarOdometryParams& params,
    std::vector<std::vector<Point3Di>>& pointsPerFile,
    Imu& imu_data,
    bool debugMsg)
{
    InputFileSpans unused;
    return load_data(input_file_names, params, pointsPerFile, imu_data, debugMsg, unused);
}

bool load_data(
    std::vector<std::string>& input_file_names,
    LidarOdometryParams& params,
    std::vector<std::vector<Point3Di>>& pointsPerFile,
    Imu& imu_data,
    bool debugMsg,
    InputFileSpans& fileSpans)
{
    fileSpans = {};
    if (!params.run_report || params.run_report->live().status != "running")
        params.run_report = std::make_shared<RunReport>(
            input_file_names.empty() ? fs::path{} : fs::path(input_file_names.front()).parent_path(), params.points_global_spill_directory);
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Loading);
    HDMAP_ZONE_SCOPE("load_data");
    std::shared_ptr<RecordingSource> source = LazCsvSource::open(input_file_names, debugMsg);
    if (!source)
        return false;
    return load_from_source(source, params, pointsPerFile, imu_data, fileSpans);
}

bool load_data(
    const std::shared_ptr<RecordingSource>& source,
    LidarOdometryParams& params,
    std::vector<std::vector<Point3Di>>& pointsPerFile,
    Imu& imu_data,
    InputFileSpans& fileSpans)
{
    fileSpans = {};
    if (!params.run_report || params.run_report->live().status != "running")
        params.run_report = std::make_shared<RunReport>(source->workingDirectory(), params.points_global_spill_directory);
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Loading);
    HDMAP_ZONE_SCOPE("load_data");
    return load_from_source(source, params, pointsPerFile, imu_data, fileSpans);
}

void calculate_trajectory(Trajectory& trajectory, Imu& imu_data, LidarOdometryParams& params, bool debugMsg)
{
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Initialization);
    HDMAP_ZONE_SCOPE("calculate_trajectory");

    const float RAD_TO_DEG = 180.0f / static_cast<float>(M_PI);
    int counter = 1;

    std::cout << "start calculating trajectory.." << std::endl;

    // a second run in the same process (GUI) starts from nothing, as the first one does
    trajectory.clear();
    params.estimated_gyro_bias_dps = Eigen::Vector3d::Zero();

    if (params.use_vqf)
    {
        // ---- VQF path ----
        double avg_dt = 1.0 / 200.0;
        if (imu_data.size() >= 2)
        {
            const double t0 = std::get<0>(imu_data.front()).first;
            const double t1 = std::get<0>(imu_data.back()).first;
            const double duration = t1 - t0;

            if (t1 > t0)
                avg_dt = duration / static_cast<double>(imu_data.size() - 1);

            if (duration > 24 * 60 * 60)
            {
                std::cerr << "ERROR: Session is absurdly long : start time : " << t0 << ", end time " << t1 << std::endl;
                std::cerr << "ERROR: Setting rate to " << 1.0 / 200.0 << std::endl;
                avg_dt = 1.0 / 200.0;
            }
        }
        if (std::fabs(avg_dt - 1.0 / 200.0) > 0.01)
        {
            std::cerr << "WARNING: The dt found is strange : " << avg_dt << std::endl;
        }

        VQFParams vqf_params = buildVQFParams(params);
        VQF vqf(vqf_params, avg_dt);
        std::cout << "AHRS: VQF (tauAcc=" << vqf_params.tauAcc << ", useMag=" << (params.vqf_useMagnetometer ? "true" : "false")
                  << ", dt=" << avg_dt << ", samples=" << imu_data.size() << ")" << std::endl;

        for (const auto& [timestamp_pair, gyr, acc] : imu_data)
        {
            const double g = 9.80665;
            vqf_real_t gyr_vqf[3] = { static_cast<double>(gyr.x()), static_cast<double>(gyr.y()), static_cast<double>(gyr.z()) };
            vqf_real_t acc_vqf[3] = { static_cast<double>(acc.x()) * g,
                                      static_cast<double>(acc.y()) * g,
                                      static_cast<double>(acc.z()) * g };

            vqf.update(gyr_vqf, acc_vqf);

            vqf_real_t quat[4];
            if (params.vqf_useMagnetometer)
                vqf.getQuat9D(quat);
            else
                vqf.getQuat6D(quat);
            Eigen::Quaterniond d(quat[0], quat[1], quat[2], quat[3]);
            Eigen::Affine3d t{ Eigen::Matrix4d::Identity() };
            t.rotate(d);

            RawIMUData rawImuData{ timestamp_pair.first,
                                   { static_cast<double>(acc.x()), static_cast<double>(acc.y()), static_cast<double>(acc.z()) },
                                   { static_cast<double>(gyr.x()), static_cast<double>(gyr.y()), static_cast<double>(gyr.z()) } };
            trajectory[timestamp_pair.first] = std::make_tuple(t.matrix(), timestamp_pair.second, rawImuData);

            if (debugMsg)
            {
                counter++;
                if (counter % 100 == 0)
                {
                    Eigen::Vector3d euler = d.toRotationMatrix().eulerAngles(0, 1, 2) * (180.0 / M_PI);
                    std::cout << "Roll " << euler.x() << ", Pitch " << euler.y() << ", Yaw " << euler.z() << " [" << counter << " of "
                              << imu_data.size() << "]" << std::endl;
                }
            }
        }
    }
    else
    {
        // ---- Fusion (Madgwick) path ----
        FusionAhrs ahrs;
        FusionAhrsInitialise(&ahrs);

        if (params.fusionConventionNwu)
            ahrs.settings.convention = FusionConventionNwu;
        else if (params.fusionConventionEnu)
            ahrs.settings.convention = FusionConventionEnu;
        else if (params.fusionConventionNed)
            ahrs.settings.convention = FusionConventionNed;
        ahrs.settings.gain = static_cast<float>(params.fusion_gain);

        // Gyro bias estimation from first 1000 stationary samples
        double bias_gyr_x = 0.0, bias_gyr_y = 0.0, bias_gyr_z = 0.0;
        if (params.use_removie_imu_bias_from_first_stationary_scan && imu_data.size() > 1000)
        {
            std::vector<double> gyr_x, gyr_y, gyr_z;
            gyr_x.reserve(1000);
            gyr_y.reserve(1000);
            gyr_z.reserve(1000);
            for (int i = 0; i < 1000; i++)
            {
                const auto& [timestamp_pair, gyr, acc] = imu_data[i];
                gyr_x.push_back(gyr.x() * RAD_TO_DEG);
                gyr_y.push_back(gyr.y() * RAD_TO_DEG);
                gyr_z.push_back(gyr.z() * RAD_TO_DEG);
            }
            std::nth_element(gyr_x.begin(), gyr_x.begin() + 500, gyr_x.end());
            std::nth_element(gyr_y.begin(), gyr_y.begin() + 500, gyr_y.end());
            std::nth_element(gyr_z.begin(), gyr_z.begin() + 500, gyr_z.end());
            bias_gyr_x = gyr_x[500];
            bias_gyr_y = gyr_y[500];
            bias_gyr_z = gyr_z[500];
            params.estimated_gyro_bias_dps = Eigen::Vector3d(bias_gyr_x, bias_gyr_y, bias_gyr_z);

            std::cout << "------------------\nGYRO BIAS\n"
                      << "bias_gyr_x [deg/s]: " << bias_gyr_x << "\n"
                      << "bias_gyr_y [deg/s]: " << bias_gyr_y << "\n"
                      << "bias_gyr_z [deg/s]: " << bias_gyr_z << "\n------------------" << std::endl;
        }

        std::cout << "AHRS: Fusion (gain=" << params.fusion_gain << ", samples=" << imu_data.size() << ")" << std::endl;

        bool first = true;
        double last_ts = 0.0;

        for (const auto& [timestamp_pair, gyr, acc] : imu_data)
        {
            const FusionVector gyroscope = { static_cast<float>(gyr.x() * RAD_TO_DEG) - static_cast<float>(bias_gyr_x),
                                             static_cast<float>(gyr.y() * RAD_TO_DEG) - static_cast<float>(bias_gyr_y),
                                             static_cast<float>(gyr.z() * RAD_TO_DEG) - static_cast<float>(bias_gyr_z) };
            const FusionVector accelerometer = { acc.x(), acc.y(), acc.z() };

            if (first)
            {
                FusionAhrsUpdateNoMagnetometer(&ahrs, gyroscope, accelerometer, 1.0f / 200.0f);
                first = false;
            }
            else
            {
                float ts_diff = static_cast<float>(timestamp_pair.first - last_ts);
                FusionAhrsUpdateNoMagnetometer(&ahrs, gyroscope, accelerometer, ts_diff);
            }
            last_ts = timestamp_pair.first;

            FusionQuaternion quat = FusionAhrsGetQuaternion(&ahrs);
            Eigen::Quaterniond d{ quat.element.w, quat.element.x, quat.element.y, quat.element.z };
            Eigen::Affine3d t{ Eigen::Matrix4d::Identity() };
            t.rotate(d);

            RawIMUData rawImuData{ timestamp_pair.first,
                                   { static_cast<double>(acc.x()), static_cast<double>(acc.y()), static_cast<double>(acc.z()) },
                                   { static_cast<double>(gyr.x()), static_cast<double>(gyr.y()), static_cast<double>(gyr.z()) } };
            trajectory[timestamp_pair.first] = std::make_tuple(t.matrix(), timestamp_pair.second, rawImuData);

            if (debugMsg)
            {
                counter++;
                if (counter % 100 == 0)
                {
                    const FusionEuler euler = FusionQuaternionToEuler(quat);
                    std::cout << "Roll " << euler.angle.roll << ", Pitch " << euler.angle.pitch << ", Yaw " << euler.angle.yaw << " ["
                              << counter << " of " << imu_data.size() << "]" << std::endl;
                }
            }
        }
    }
}

bool compute_step_1(
    std::vector<std::vector<Point3Di>>& pointsPerFile,
    LidarOdometryParams& params,
    Trajectory& trajectory,
    std::vector<WorkerData>& worker_data,
    const std::atomic<bool>& pause)
{
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Cache);
    HDMAP_ZONE_SCOPE("compute_step_1");
    ++params.initial_points_revision;
    int number_of_initial_points = 0;
    double timestamp_begin = 0.0;

    // Step 1: Pre-reserve to avoid vector reallocations
    params.initial_points.clear(); // not the previous run's points
    params.initial_points.reserve(params.threshold_initial_points);

    auto& ppf = pointsPerFile;
    const auto& loader = params.raw_cloud_loader; // null unless lazy_load_raw_clouds
    if (loader)
    {
        if (ppf.size() != loader->n.size())
            return step_1_failed(params, "lazy_load_raw_clouds: the cloud vector does not belong to the last load_data");
        // the flags describe THIS vector: a re-run reads every file again, and a file counts as loaded only if it is
        for (size_t i = 0; i < ppf.size(); i++)
        {
            loader->loaded[i] = !ppf[i].empty();
            loader->done[i] = 0;
        }
    }
    // no read may be left running, also after an early return
    struct ReadAheadGuard
    {
        RawCloudLoader* loader;
        ~ReadAheadGuard()
        {
            if (loader)
                loader->drop_read_ahead();
        }
    } read_ahead_guard{ loader.get() };
    for (size_t fi = 0; fi < pointsPerFile.size(); fi++)
    {
        if (loader && !loader->ensure(ppf, fi))
            return step_1_failed(params, loader->error);
        const auto& pp = pointsPerFile[fi];
        // number_of_points += pp.size();
        for (const auto& p : pp)
        {
            number_of_initial_points++;
            params.initial_points.push_back(p);
            if (number_of_initial_points > params.threshold_initial_points)
            {
                timestamp_begin = p.timestamp;
                break;
            }
        }
        if (number_of_initial_points > params.threshold_initial_points)
            break;
    }

    std::vector<std::pair<double, double>> timestamps;
    std::vector<Eigen::Affine3d> poses;
    std::vector<RawIMUData> raw_imu_data;

    timestamps.reserve(trajectory.size());
    poses.reserve(trajectory.size());
    raw_imu_data.reserve(trajectory.size());

    for (const auto& [time, pose_tuple] : trajectory)
    {
        if (time < timestamp_begin)
            continue;

        poses.emplace_back(std::get<0>(pose_tuple));
        timestamps.emplace_back(time, std::get<1>(pose_tuple));
        raw_imu_data.emplace_back(std::get<2>(pose_tuple));
    }

    timestamps.shrink_to_fit();
    poses.shrink_to_fit();
    raw_imu_data.shrink_to_fit();

    std::cout << "number of poses: " << poses.size() << std::endl;

    if (poses.empty())
        return step_1_failed(
            params,
            "No trajectory poses after the initial points: the IMU data is missing or ends before the LiDAR data (" +
                std::to_string(trajectory.size()) + " IMU poses in total)");

    int threshold = params.threshold_nr_poses;

    // the nodes: chunks of `threshold` poses; a long enough stretch at rest is one node ("merge") or chunks kept out of
    // the map ("skip_map_update")
    const StationaryMode stationary_mode = parse_stationary_mode(params.stationary_mode);
    if (stationary_mode == StationaryMode::Off && params.stationary_mode != "off")
        spdlog::warn("unknown stationary_mode '{}', using 'off'", params.stationary_mode);
    std::vector<std::pair<double, double>> rest_segments;
    params.stationary_segments.clear();
    params.lidar_hessians.clear();
    if (stationary_mode != StationaryMode::Off)
    {
        rest_segments = detect_stationary_segments(trajectory, params);
        for (const auto& [t_start, t_end] : rest_segments)
            params.stationary_segments.push_back({ t_start, t_end, {} });
    }
    std::vector<double> pose_times;
    pose_times.reserve(timestamps.size());
    for (const auto& t : timestamps)
        pose_times.push_back(t.first);
    const std::vector<NodeRange> nodes =
        plan_nodes(pose_times, threshold, rest_segments, params.stationary_min_duration, stationary_mode == StationaryMode::Merge);
    // a node takes its points up to the first pose of the next node; 0.01 s is the gap allowed below between a point and its pose
    std::vector<double> node_points_end;
    node_points_end.reserve(nodes.size());
    for (const NodeRange& node : nodes)
        node_points_end.push_back(node_points_end_time(pose_times, node, 0.01));
    pose_times = {};

    const size_t n_iter = nodes.size();
    worker_data.clear();
    worker_data.reserve(n_iter);

    std::filesystem::path wdp_cache = params.working_directory_cache;

    if (!fs::exists(wdp_cache))
    {
        std::cout << "Creating folder: " << wdp_cache << "\n";
        fs::create_directories(wdp_cache); // with a cache location that does not exist yet
    }

    for (size_t i = 0; i < n_iter; i++)
    {
        if (i % 50 == 0)
            std::cout << "\rrunning iterations: " << i + 1 << "/" << n_iter << std::endl << std::flush;

        const size_t start_idx = nodes[i].begin;
        const size_t end_idx = nodes[i].end;
        const size_t node_size = end_idx - start_idx;

        WorkerData& wd = worker_data.emplace_back(); // construct in-place
        wd.intermediate_trajectory.reserve(node_size);
        wd.intermediate_trajectory_motion_model.reserve(node_size);
        wd.intermediate_trajectory_timestamps.reserve(node_size);
        wd.imu_om_fi_ka.reserve(node_size);
        wd.raw_imu_data.reserve(node_size);
        // a merged stretch at rest: every pose is the first one, so the node stays rigid when the trajectory is propagated
        wd.stationary = nodes[i].segment >= 0 && stationary_mode == StationaryMode::Merge;
        wd.skip_map_update = nodes[i].segment >= 0 && stationary_mode == StationaryMode::SkipMapUpdate;

        for (size_t idx = start_idx; idx < end_idx; idx++)
        {
            const Eigen::Affine3d& pose = wd.stationary ? poses[start_idx] : poses[idx];
            wd.intermediate_trajectory.emplace_back(pose);
            wd.intermediate_trajectory_motion_model.emplace_back(pose);
            wd.intermediate_trajectory_timestamps.emplace_back(timestamps[idx]);

            const TaitBryanPose tb = pose_tait_bryan_from_affine_matrix(poses[idx]);
            // wd.imu_roll_pitch.emplace_back(tb.om, tb.fi);
            wd.imu_om_fi_ka.emplace_back(tb.om, tb.fi, tb.ka);

            wd.raw_imu_data.emplace_back(raw_imu_data[idx]);
        }

        std::vector<Point3Di> points;

        if (loader)
        {
            auto& L = *loader;
            const double t0 = wd.intermediate_trajectory_timestamps[0].first;
            const double t1 = node_points_end[i];
            for (size_t index = 0; index < pointsPerFile.size(); index++)
            {
                if (L.n[index] == 0)
                    continue;
                if (L.t_last[index] < t0) // every later chunk starts later still: never read again
                    L.release(ppf, index);
                else if (L.t_first[index] < t1) // may hold points in [t0, t1): load; the search below decides
                {
                    if (!L.ensure(ppf, index))
                        return step_1_failed(params, L.error);
                }
            }
        }

        for (size_t index = 0; index < pointsPerFile.size(); index++)
        {
            auto lower = std::lower_bound(
                pointsPerFile[index].begin(),
                pointsPerFile[index].end(),
                wd.intermediate_trajectory_timestamps[0].first,
                [](const Point3Di& point, double timestamp)
                {
                    return point.timestamp < timestamp;
                });
            auto upper = std::lower_bound(
                pointsPerFile[index].begin(),
                pointsPerFile[index].end(),
                node_points_end[i],
                [](const Point3Di& point, double timestamp)
                {
                    return point.timestamp < timestamp;
                });
            points.reserve(points.size() + std::distance(lower, upper));
            if (lower != upper)
                points.insert(points.end(), std::make_move_iterator(lower), std::make_move_iterator(upper));
        }

        // correct points timestamps
        if (params.use_uniform_point_timestamps && wd.intermediate_trajectory_timestamps.size() > 2)
        {
            double ts_begin = wd.intermediate_trajectory_timestamps[0].first;
            double ts_step = (node_points_end[i] - wd.intermediate_trajectory_timestamps[0].first) / points.size();

            for (size_t pp = 0; pp < points.size(); pp++)
                points[pp].timestamp = ts_begin + pp * ts_step;
        }

        for (size_t k = 0; k < points.size(); k++)
        {
            Point3Di& p = points[k];
            // the last pose at or before the point: the first point of the node, at the time of pose 0, gets pose 0
            auto after = std::upper_bound(
                wd.intermediate_trajectory_timestamps.begin(),
                wd.intermediate_trajectory_timestamps.end(),
                p.timestamp,
                [](double lhs, const std::pair<double, double>& rhs) -> bool
                {
                    return lhs < rhs.first;
                });

            int index_pose = std::distance(wd.intermediate_trajectory_timestamps.begin(), after) - 1;

            if (index_pose >= 0 && index_pose < wd.intermediate_trajectory_timestamps.size() &&
                std::abs(p.timestamp - wd.intermediate_trajectory_timestamps[index_pose].first) <= 0.01)
                p.index_pose = index_pose;
            else
                p.index_pose = -1;
        }

        auto it = std::remove_if(
            points.begin(),
            points.end(),
            [](const Point3Di& p)
            {
                return p.index_pose == -1;
            });
        points.erase(it, points.end());

        if (points.size() <= 1000)
            worker_data.pop_back();
        else
        {
            if (nodes[i].segment >= 0)
                params.stationary_segments[nodes[i].segment].worker_indices.push_back(static_cast<int>(worker_data.size()) - 1);

            // the points the odometry works on, stored as indices into the original points instead of a second copy
            std::vector<uint32_t> intermediate_points;

            if (params.decimation > 0.0 && points.size() > 1000)
                intermediate_points = decimate_indices(points, params.decimation, params.decimation, params.decimation);
            if (intermediate_points.empty()) // ensure we always have intermediate points
            {
                intermediate_points.resize(points.size());
                std::iota(intermediate_points.begin(), intermediate_points.end(), 0u);
            }

            std::string original_points_cache_filename = "original_points_" + std::to_string(worker_data.size()) + ".cache";
            wd.original_points_cache_file_name = wdp_cache / original_points_cache_filename;

            if (!save_cache_data(params, wd.original_points_cache_file_name.string(), points))
            {
                std::cout << "problem with save_vector_data file '" << wd.original_points_cache_file_name.string() << "'" << std::endl;
                std::cout << __FILE__ << " " << __LINE__ << std::endl;
                return false;
            }
            wd.original_points_count = points.size();

            std::string intermediate_points_cache_filename = "intermediate_points_" + std::to_string(worker_data.size()) + ".cache";
            wd.intermediate_points_cache_file_name = wdp_cache / intermediate_points_cache_filename;

            if (!save_cache_data(params, wd.intermediate_points_cache_file_name.string(), intermediate_points))
                return false;
            wd.intermediate_points_count = intermediate_points.size();
        }

        if (pause)
        {
            if (params.run_report)
                params.run_report->pause(true);
            while (pause)
                std::this_thread::sleep_for(std::chrono::seconds(1));
            if (params.run_report)
                params.run_report->pause(false);
        }
    }

    std::cout << "\rrunning iterations: " << n_iter << " (done)" << std::flush;
    std::cout << std::endl;

    for (const StationarySegment& segment : params.stationary_segments)
    {
        const double duration = segment.t_end - segment.t_start;
        if (segment.worker_indices.empty())
            spdlog::info("stationary segment {:.3f} - {:.3f} ({:.1f} s): not handled", segment.t_start, segment.t_end, duration);
        else if (stationary_mode == StationaryMode::Merge)
            spdlog::info(
                "stationary segment {:.3f} - {:.3f} ({:.1f} s): merged into node {} ({} poses)",
                segment.t_start,
                segment.t_end,
                duration,
                segment.worker_indices.front(),
                worker_data[segment.worker_indices.front()].intermediate_trajectory.size());
        else
            spdlog::info(
                "stationary segment {:.3f} - {:.3f} ({:.1f} s): nodes {} - {} kept out of the map",
                segment.t_start,
                segment.t_end,
                duration,
                segment.worker_indices.front(),
                segment.worker_indices.back());
    }

    if (params.run_report)
        params.run_report->cachePrepared();
    params.m_g = worker_data[0].intermediate_trajectory[0];
    return true;
}

bool run_consistency(std::vector<WorkerData>& worker_data, const LidarOdometryParams& params, std::string& error)
{
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Consistency);
    std::cout << "Point cloud consistency and trajectory smoothness START" << std::endl;
    // a failure in a later iteration must not leave the trajectory of the earlier ones
    std::vector<std::vector<Eigen::Affine3d>> trajectory_before(worker_data.size());
    std::vector<std::vector<Eigen::Affine3d>> motion_model_before(worker_data.size());
    for (size_t ii = 0; ii < worker_data.size(); ii++)
    {
        trajectory_before[ii] = worker_data[ii].intermediate_trajectory;
        motion_model_before[ii] = worker_data[ii].intermediate_trajectory_motion_model;
    }
    for (int i = 0; i < params.num_constistency_iter; i++)
    {
        std::cout << "Iteration " << i + 1 << " of " << params.num_constistency_iter << std::endl;
        for (int ii = 0; ii < worker_data.size(); ii++)
        {
            worker_data[ii].intermediate_trajectory_motion_model = worker_data[ii].intermediate_trajectory;
        }
        const bool success =
            !params.use_mutliple_gaussian ? Consistency(worker_data, params, error) : Consistency2(worker_data, params, error);
        if (!success)
        {
            for (size_t ii = 0; ii < worker_data.size(); ii++)
            {
                worker_data[ii].intermediate_trajectory = std::move(trajectory_before[ii]);
                worker_data[ii].intermediate_trajectory_motion_model = std::move(motion_model_before[ii]);
            }
            spdlog::error("{}; trajectory left as before consistency", error);
            timing.finish();
            if (params.run_report)
            {
                // results saved later are still valid (trajectory restored), so partial_failure, not failed
                params.run_report->fail(error);
                params.run_report->finishOperation();
                if (!params.run_report->updateReports())
                    std::cerr << "Could not update results report after failed consistency\n";
            }
            return false;
        }
    }
    std::cout << "Point cloud consistency and trajectory smoothness FINISHED" << std::endl;
    timing.finish();
    if (params.run_report)
        params.run_report->finishOperation();
    return true;
}

static bool write_result_files(
    std::vector<WorkerData>& worker_data, LidarOdometryParams& params, const fs::path& outwd, double elapsed_time_s)
{
    bool success = true;
    HDMAP_ZONE_SCOPE("save_result");
    std::filesystem::create_directory(outwd);
    // concatenate data
    std::vector<WorkerData> worker_data_concatenated;
    WorkerData wd;
    int counter = 0;
    int pose_offset = 0;
    std::vector<int> point_sizes_per_chunk;

    int original_points_to_save_counter = 0;
    std::vector<int> scan_of_worker(worker_data.size(), -1); // the scan_lio_N each node went into
    // per scan, the nodes it is made of and the index of each node's first pose in the scan's trajectory
    std::vector<std::vector<std::pair<int, int>>> nodes_of_scan(1);

    // closes the scan being collected: its trajectory goes to worker_data_concatenated, its points are read from the
    // nodes' cache files when the scan is written
    const auto flush_scan = [&]()
    {
        original_points_to_save_counter++;

        worker_data_concatenated.push_back(wd);
        nodes_of_scan.emplace_back();
        wd.intermediate_trajectory.clear();
        wd.intermediate_trajectory_timestamps.clear();
        wd.imu_om_fi_ka.clear();

        counter = 0;
        pose_offset = 0;
    };

    for (int i = 0; i < worker_data.size(); i++)
    {
        // a stretch at rest is a scan of its own, so steps 2 and 3 move it as one rigid body
        if (worker_data[i].stationary && counter > 0)
            flush_scan();

        size_t point_count = 0;
        if (!vector_data_size<Point3Di>(worker_data[i].original_points_cache_file_name.string(), point_count) ||
            (worker_data[i].original_points_count != 0 && point_count != worker_data[i].original_points_count))
        {
            if (params.run_report)
                params.run_report->fail("Cannot read export cache");
            std::cout << "problem with reading file '" << worker_data[i].original_points_cache_file_name.string() << "'" << std::endl;
            return false;
        }

        if (i % 1000 == 0)
        {
            std::cout << "processing worker_data " << (i + 1) << "/" << static_cast<int>(worker_data.size()) << " \n";
        }
        point_sizes_per_chunk.push_back(point_count);
        nodes_of_scan.back().emplace_back(i, pose_offset);

        wd.intermediate_trajectory.insert(
            std::end(wd.intermediate_trajectory),
            std::begin(worker_data[i].intermediate_trajectory),
            std::end(worker_data[i].intermediate_trajectory));

        wd.intermediate_trajectory_timestamps.insert(
            std::end(wd.intermediate_trajectory_timestamps),
            std::begin(worker_data[i].intermediate_trajectory_timestamps),
            std::end(worker_data[i].intermediate_trajectory_timestamps));

        wd.imu_om_fi_ka.insert(std::end(wd.imu_om_fi_ka), std::begin(worker_data[i].imu_om_fi_ka), std::end(worker_data[i].imu_om_fi_ka));
        pose_offset += worker_data[i].intermediate_trajectory.size();

        scan_of_worker[i] = original_points_to_save_counter;
        counter++;
        if (counter > 50 || worker_data[i].stationary)
            flush_scan();
    }

    if (counter > params.min_counter_concatenated_trajectory_nodes)
        flush_scan();

    fs::path point_sizes_path = outwd / "point_sizes_per_chunk.json";
    nlohmann::json j_point_sizes = point_sizes_per_chunk;
    std::ofstream out_point_sizes(point_sizes_path);
    if (!out_point_sizes)
    {
        success = false;
        std::cerr << "Failed to open " << point_sizes_path << " for writing point sizes per chunk.\n";
    }
    else
    {
        out_point_sizes << j_point_sizes.dump(2);
        out_point_sizes.close();
        success = static_cast<bool>(out_point_sizes) && success;
    }

    if (parse_stationary_mode(params.stationary_mode) != StationaryMode::Off)
    {
        nlohmann::json j_stationary;
        j_stationary["stationary_mode"] = params.stationary_mode;
        j_stationary["stationary_rest_min_t"] = params.stationary_rest_min_t;
        j_stationary["stationary_rest_th_acc"] = params.stationary_rest_th_acc;
        j_stationary["stationary_min_duration"] = params.stationary_min_duration;
        nlohmann::json j_segments = nlohmann::json::array();
        for (const StationarySegment& segment : params.stationary_segments)
        {
            nlohmann::json j_segment;
            j_segment["t_start"] = segment.t_start;
            j_segment["t_end"] = segment.t_end;
            j_segment["duration"] = segment.t_end - segment.t_start;
            j_segment["handled"] = !segment.worker_indices.empty();
            std::vector<int> scan_indices; // the scan_lio_N its nodes went into, ascending
            for (const int w : segment.worker_indices)
            {
                const int scan = w < static_cast<int>(scan_of_worker.size()) ? scan_of_worker[w] : -1;
                if (scan >= 0 && scan < static_cast<int>(worker_data_concatenated.size()) &&
                    (scan_indices.empty() || scan_indices.back() != scan))
                    scan_indices.push_back(scan);
            }
            j_segment["scan_indices"] = scan_indices;
            j_segments.push_back(j_segment);
        }
        j_stationary["segments"] = j_segments;

        const fs::path stationary_path = outwd / "stationary_segments.json";
        std::ofstream out_stationary(stationary_path);
        if (!out_stationary)
        {
            success = false;
            std::cerr << "Failed to open " << stationary_path << " for writing stationary segments.\n";
        }
        else
        {
            out_stationary << j_stationary.dump(2);
            out_stationary.close();
            success = static_cast<bool>(out_stationary) && success;
        }
    }

    std::vector<Eigen::Affine3d> m_poses;
    std::vector<std::string> file_names;
    std::vector<std::vector<int>> index_poses;

    //! What became of one scan.
    struct ScanResult
    {
        bool success = true;
        bool stop = false; //!< the export cannot go on
        std::string unreadable_cache;
        std::vector<int> index_poses;
    };
    std::mutex console_mutex;
    const auto write_scan = [&](int i)
    {
        ScanResult result;
        fs::path path(outwd);
        std::string filename = ("scan_lio_" + std::to_string(i) + ".laz");
        path /= filename;

        std::vector<Eigen::Vector3d> global_pointcloud;
        std::vector<unsigned short> intensity;
        std::vector<double> timestamps;
        std::vector<std::array<uint8_t, 3>> colors;

        std::vector<Point3Di> original_points_to_save;
        for (const auto& [node, first_pose] : nodes_of_scan[i])
        {
            std::vector<Point3Di> original_points;
            if (!load_vector_data(worker_data[node].original_points_cache_file_name.string(), original_points) ||
                (worker_data[node].original_points_count != 0 && original_points.size() != worker_data[node].original_points_count))
            {
                result.stop = true;
                result.unreadable_cache = worker_data[node].original_points_cache_file_name.string();
                return result;
            }
            for (auto& point : original_points)
                point.index_pose += first_pose;
            original_points_to_save.insert(original_points_to_save.end(), original_points.begin(), original_points.end());
        }

        points_to_vector(
            original_points_to_save,
            worker_data_concatenated[i].intermediate_trajectory,
            params.threshould_output_filter,
            &result.index_poses,
            global_pointcloud,
            intensity,
            timestamps,
            true,
            params.save_index_pose,
            &colors);

        // write rgb only when the input carried colour (all-zero means a colourless source)
        const bool has_colors = std::any_of(
            colors.begin(),
            colors.end(),
            [](const auto& c)
            {
                return c[0] != 0 || c[1] != 0 || c[2] != 0;
            });
        result.success =
            exportLaz(path.string(), global_pointcloud, intensity, timestamps, 0.0, 0.0, 0.0, nullptr, has_colors ? &colors : nullptr);

        // save trajectory
        std::string trajectory_filename = ("trajectory_lio_" + std::to_string(i) + ".csv");
        fs::path pathtrj(outwd);
        pathtrj /= trajectory_filename;
        {
            std::scoped_lock lock(console_mutex);
            std::cout << "saving to: " << path << " and " << pathtrj << std::endl;
        }

        ///
        std::ofstream outfile;
        outfile.open(pathtrj);
        if (!outfile.good())
        {
            std::scoped_lock lock(console_mutex);
            std::cout << "can not save file: " << pathtrj << std::endl;
            result.stop = true;
            return result;
        }

        outfile << "timestamp_nanoseconds pose00 pose01 pose02 pose03 pose10 pose11 pose12 pose13 pose20 pose21 pose22 pose23 "
                   "timestampUnix_nanoseconds om_rad fi_rad ka_rad"
                << std::endl;
        for (int j = 0; j < worker_data_concatenated[i].intermediate_trajectory.size(); j++)
        {
            auto pose =
                worker_data_concatenated[i].intermediate_trajectory[0].inverse() * worker_data_concatenated[i].intermediate_trajectory[j];

            outfile << std::setprecision(20) << worker_data_concatenated[i].intermediate_trajectory_timestamps[j].first * 1e9 << " "
                    << std::setprecision(10) << pose(0, 0) << " " << pose(0, 1) << " " << pose(0, 2) << " " << pose(0, 3) << " "
                    << pose(1, 0) << " " << pose(1, 1) << " " << pose(1, 2) << " " << pose(1, 3) << " " << pose(2, 0) << " " << pose(2, 1)
                    << " " << pose(2, 2) << " " << pose(2, 3) << " " << std::setprecision(20)
                    << worker_data_concatenated[i].intermediate_trajectory_timestamps[j].second * 1e9 << " "
                    << worker_data_concatenated[i].imu_om_fi_ka[j].x() << " " << worker_data_concatenated[i].imu_om_fi_ka[j].y() << " "
                    << worker_data_concatenated[i].imu_om_fi_ka[j].z() << " " << std::endl;
        }
        outfile.close();
        result.success = static_cast<bool>(outfile) && result.success;

        // save trajectory metadata, one row per row of the trajectory and in the axes of its poses
        const Eigen::Matrix3d map_to_scan = worker_data_concatenated[i].intermediate_trajectory[0].linear().transpose();
        const fs::path metadata_path = outwd / trajectory_metadata_file_name(std::to_string(i));
        std::ofstream out_metadata(metadata_path);
        out_metadata << trajectory_metadata_header() << '\n' << std::setprecision(20);
        for (const auto& [node, first_pose] : nodes_of_scan[i])
        {
            std::optional<LidarHessian> lidar_hessian;
            if (static_cast<size_t>(node) < params.lidar_hessians.size())
                lidar_hessian = params.lidar_hessians[node];
            if (lidar_hessian)
            {
                // through the node's own axes: the consistency may have turned the node since the odometry
                const Eigen::Matrix3d node_to_scan = map_to_scan * worker_data[node].intermediate_trajectory[0].linear();
                lidar_hessian = rotate_lidar_hessian(*lidar_hessian, node_to_scan * lidar_hessian->node_rotation.transpose());
            }
            const std::string values = trajectory_metadata_values(lidar_hessian ? &*lidar_hessian : nullptr);
            for (const auto& timestamp : worker_data[node].intermediate_trajectory_timestamps)
                out_metadata << timestamp.first * 1e9 << " " << node << " " << values << '\n';
        }
        out_metadata.close();
        if (!out_metadata)
        {
            std::scoped_lock lock(console_mutex);
            std::cerr << "Failed to write " << metadata_path << ".\n";
            result.success = false;
        }
        return result;
    };

    // a scan is in memory several times while it is written, so only a few are written at once
    constexpr int max_scans_at_once = 4;
    std::vector<ScanResult> results(worker_data_concatenated.size());
    std::atomic<bool> stop{ false };
    tbb::task_arena arena(max_scans_at_once);
    arena.execute(
        [&]
        {
            tbb::parallel_for(
                size_t(0),
                results.size(),
                [&](size_t i)
                {
                    if (stop)
                        return;
                    results[i] = write_scan(static_cast<int>(i));
                    if (results[i].stop)
                        stop = true;
                },
                tbb::simple_partitioner());
        });

    for (size_t i = 0; i < results.size(); i++)
    {
        ScanResult& result = results[i];
        if (!result.unreadable_cache.empty())
        {
            if (params.run_report)
                params.run_report->fail("Cannot read export cache");
            std::cout << "problem with load_vector_data file '" << result.unreadable_cache << "'" << std::endl;
        }
        if (result.stop)
            return false;
        success = result.success && success;
        if (params.save_index_pose)
            index_poses.push_back(std::move(result.index_poses));
        m_poses.push_back(worker_data_concatenated[i].intermediate_trajectory[0]);
        file_names.push_back("scan_lio_" + std::to_string(i) + ".laz");
    }

    fs::path path(outwd);
    path /= "session_ini_poses.mri";
    success = save_poses(path.string(), m_poses, file_names) && success;
    fs::path path2(outwd);
    path2 /= "session_poses.mrp";
    success = save_poses(path2.string(), m_poses, file_names) && success;

    fs::path index_poses_path = outwd / "index_poses.json";
    if (params.save_index_pose)
    {
        nlohmann::json j_index_poses = index_poses;
        std::ofstream out_index(index_poses_path);
        if (!out_index)
        {
            success = false;
            std::cerr << "Failed to open " << index_poses_path << " for writing index poses.\n";
        }
        else
        {
            out_index << j_index_poses.dump(2);
            out_index.close();
            success = static_cast<bool>(out_index) && success;
        }
    }

    fs::path path3(outwd);
    path3 /= "session.mjs";

    // save session file
    std::cout << "saving file: '" << path3 << "'" << std::endl;

    nlohmann::json jj;
    nlohmann::json j;

    // Paths are stored relative to the session file, so the result folder can be moved
    const std::string session_file = path3.string();

    j["offset_x"] = 0.0;
    j["offset_y"] = 0.0;
    j["offset_z"] = 0.0;
    j["folder_name"] = toSessionPath(outwd.string(), session_file);
    j["out_folder_name"] = toSessionPath(outwd.string(), session_file);
    j["poses_file_name"] = toSessionPath(path2.string(), session_file);
    j["initial_poses_file_name"] = toSessionPath(path.string(), session_file);
    j["out_poses_file_name"] = toSessionPath(path2.string(), session_file);
    j["lidar_odometry_version"] = HDMAPPING_CONFIGURE_PROJECT_VERSION;
    j["length of trajectory[m]"] = params.total_length_of_calculated_trajectory;
    j["elapsed time seconds"] = elapsed_time_s;
    if (params.save_index_pose)
    {
        j["index_poses_path"] = toSessionPath(index_poses_path.string(), session_file);
    }
    j["point_sizes_path"] = toSessionPath(point_sizes_path.string(), session_file);
    j["decimation"] = params.decimation;
    j["threshold_nr_poses"] = params.threshold_nr_poses;

    jj["Session Settings"] = j;

    nlohmann::json jlaz_file_names;
    for (int i = 0; i < worker_data_concatenated.size(); i++)
    {
        fs::path path(outwd);
        std::string filename = ("scan_lio_" + std::to_string(i) + ".laz");
        path /= filename;
        std::cout << "adding file: " << path << std::endl;

        nlohmann::json jfn{ { "file_name", toSessionPath(path.string(), session_file) } };
        jlaz_file_names.push_back(jfn);
    }
    jj["laz_file_names"] = jlaz_file_names;

    std::ofstream fs(path3.string());
    fs << jj.dump(2);
    fs.close();
    success = static_cast<bool>(fs) && success;

    // Save parameters to TOML file (loadable parameters only)
    success = save_parameters_toml(params, outwd, elapsed_time_s) && success;

    // Save processing results and complex data to JSON file
    return success;
}

bool save_result(std::vector<WorkerData>& worker_data, LidarOdometryParams& params, fs::path outwd, double elapsed_time_s)
{
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Export);
    if (params.run_report)
    {
        params.run_report->addVolume(outwd.parent_path(), "output");
        elapsed_time_s = params.run_report->stageSeconds(RunReport::Stage::Odometry);
    }
    bool success = false;
    try
    {
        success = write_result_files(worker_data, params, outwd, elapsed_time_s);
    } catch (const std::exception& error)
    {
        if (params.run_report)
            params.run_report->fail(error.what());
        std::cerr << "Result export failed: " << error.what() << '\n';
    }
    timing.finish();
    if (params.run_report)
    {
        if (!success)
            params.run_report->fail("One or more result writers failed");
        params.run_report->finishOperation(success ? "completed" : "failed");
    }
    return save_processing_results_json(params, outwd, elapsed_time_s) && success;
}

void filter_reference_buckets(LidarOdometryParams& params)
{
    std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);
    ++params.buckets_indoor_revision;
    ++params.buckets_outdoor_revision;
    NDTBucketMapType reference_buckets_out;
    for (const auto& b : params.buckets_indoor)
    {
        if (b.second.number_of_points > 10)
        {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(b.second.cov, Eigen::ComputeEigenvectors);

            auto eigen_values = eigen_solver.eigenvalues();
            double sum_ev = eigen_values.x() + eigen_values.y() + eigen_values.z();
            double ev1 = eigen_values.x();
            double ev2 = eigen_values.y();
            double ev3 = eigen_values.z();

            double planarity = 1 - ((3 * ev1 / sum_ev) * (3 * ev2 / sum_ev) * (3 * ev3 / sum_ev));
            if (planarity > 0.7)
            {
                reference_buckets_out[b.first] = b.second;
            }
        }
    }
    params.buckets_indoor = reference_buckets_out;

    NDTBucketMapType reference_buckets_out2;
    for (const auto& b : params.buckets_indoor)
    {
        if (b.second.number_of_points > 10)
        {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(b.second.cov, Eigen::ComputeEigenvectors);

            auto eigen_values = eigen_solver.eigenvalues();
            double sum_ev = eigen_values.x() + eigen_values.y() + eigen_values.z();
            double ev1 = eigen_values.x();
            double ev2 = eigen_values.y();
            double ev3 = eigen_values.z();

            double planarity = 1 - ((3 * ev1 / sum_ev) * (3 * ev2 / sum_ev) * (3 * ev3 / sum_ev));
            if (planarity > 0.7)
            {
                reference_buckets_out2[b.first] = b.second;
            }
        }
    }
    params.buckets_outdoor = reference_buckets_out2;
}

void save_trajectory_to_ascii(std::vector<WorkerData>& worker_data, std::string output_file_name)
{
    ofstream file;
    file.open(output_file_name);
    for (const auto& wd : worker_data)
    {
        for (const auto& it : wd.intermediate_trajectory)
        {
            file << it(0, 3) << " " << it(1, 3) << " " << it(2, 3) << std::endl;
        }
    }
    file.close();
}

void load_reference_point_clouds(const std::vector<std::string>& input_file_names, LidarOdometryParams& params)
{
    std::scoped_lock lock(params.mutex_buckets_indoor, params.mutex_buckets_outdoor);
    ++params.buckets_indoor_revision;
    ++params.buckets_outdoor_revision;
    ++params.reference_points_revision;
    // params.reference_buckets.clear();
    params.buckets_indoor.clear();
    params.buckets_outdoor.clear();

    params.reference_points.clear();

    for (size_t i = 0; i < input_file_names.size(); i++)
    {
        std::cout << "loading reference point cloud from: " << input_file_names[i] << std::endl;
        auto pp = load_point_cloud(input_file_names[i].c_str(), false, 0, 10000, {});
        std::cout << "loaded " << pp.size() << " reference points" << std::endl;
        params.reference_points.insert(std::end(params.reference_points), std::begin(pp), std::end(pp));
    }

    update_rgd(params.in_out_params_indoor, params.buckets_indoor, params.reference_points);
    update_rgd(params.in_out_params_outdoor, params.buckets_outdoor, params.reference_points);
    // params.buckets_indoor = params.reference_buckets;
}

std::string save_results_automatic(
    LidarOdometryParams& params, std::vector<WorkerData>& worker_data, const std::string& working_directory, double elapsed_seconds)
{
    fs::path outwd = get_next_result_path(working_directory);
    save_result(worker_data, params, outwd, elapsed_seconds);
    return outwd.string();
}

void release_raw_clouds(std::vector<std::vector<Point3Di>>& pointsPerFile, LidarOdometryParams& params)
{
    std::vector<std::vector<Point3Di>>().swap(pointsPerFile);
    params.raw_cloud_loader.reset();
    release_freed_heap();
}

void remove_cache(const LidarOdometryParams& params)
{
    if (params.working_directory_cache.empty())
        return;
    const auto previousStatus = params.run_report ? params.run_report->live().status : "completed";
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Cleanup);
    std::cout << "remove cache: '" << params.working_directory_cache << "' START" << std::endl;
    std::error_code ec;
    fs::remove_all(params.working_directory_cache, ec);
    if (ec)
        std::cerr << "remove cache: '" << params.working_directory_cache << "' FAILED: " << ec.message() << std::endl;
    else
        std::cout << "remove cache: '" << params.working_directory_cache << "' FINISHED" << std::endl;
    timing.finish();
    if (params.run_report)
    {
        params.run_report->cacheRemoved(!ec, ec.message());
        params.run_report->finishOperation(previousStatus);
        if (!params.run_report->updateReports())
            std::cerr << "Could not update results report after cache cleanup\n";
    }
}

std::vector<WorkerData> run_lidar_odometry(const std::string& input_dir, LidarOdometryParams& params)
{
    HDMAP_ZONE_SCOPE("run_lidar_odometry");
    check_output_folders(input_dir, params.session_cache_choice); // before anything is loaded
    Session session;
    std::vector<WorkerData> worker_data;
    std::vector<std::string> input_file_names;
    for (const auto& entry : std::filesystem::directory_iterator(input_dir))
    {
        if (fs::is_regular_file(entry))
        {
            input_file_names.push_back(entry.path().string());
        }
    }
    std::vector<std::vector<Point3Di>> pointsPerFile;
    Imu imu_data;
    if (!load_data(input_file_names, params, pointsPerFile, imu_data, true))
    {
        std::cout << "Calculation failed at data loading, exiting." << std::endl;
        return worker_data;
    }
    Trajectory trajectory;
    calculate_trajectory(trajectory, imu_data, params, true);

    std::atomic<bool> pause{ false };

    if (!compute_step_1(pointsPerFile, params, trajectory, worker_data, pause))
    {
        std::cout << "Calculation failed at step 1 of lidar odometry, exiting." << std::endl;
        return worker_data;
    }
    // Step 1 has cached every chunk's points to disk (worker_data[*].*_cache_file_name) and nothing after it reads
    // the raw clouds: release them instead of holding them (~56 B x every raw point; 27 GB on a 480 M-point capture)
    // through step 2. Output-identical: no later reader exists.
    release_raw_clouds(pointsPerFile, params);
    double ts_failure = 0.0;

    std::atomic<float> loProgress;
    std::atomic<bool> parked{ false };

    if (!compute_step_2(worker_data, params, ts_failure, loProgress, pause, true, parked))
    {
        std::cout << "Calculation failed at step 2 of lidar odometry, exiting." << std::endl;

        return worker_data;
    }

    return worker_data;
}

bool save_parameters_toml(const LidarOdometryParams& _params, const fs::path& outwd, double elapsed_seconds)
{
    // Get current date and time
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto tm = *std::localtime(&time_t);

    // Format: YYYY-MM-DD_HH-MM
    std::ostringstream datetime_stream;
    datetime_stream << std::put_time(&tm, "%Y-%m-%d_%H-%M");
    std::string datetime_str = datetime_stream.str();

    // Create filename with version info and datetime for TOML parameters
    std::string toml_filename = "HDMapping_params_" + _params.software_version + "_" + datetime_str + ".toml";
    fs::path toml_path = outwd / toml_filename;

    try
    {
        // Use existing TomlIO class to save loadable parameters
        TomlIO toml_io;

        bool success = toml_io.SaveParametersToTomlFile(toml_path.string(), _params);

        if (success)
        {
            std::cout << "Parameters saved to TOML file: " << toml_path << std::endl;
        }
        else
        {
            std::cerr << "Failed to save parameters to TOML file: " << toml_path << std::endl;
        }
        return success;
    } catch (const std::exception& e)
    {
        std::cerr << "Error saving parameters to TOML file: " << e.what() << std::endl;
    }
    return false;
}

bool save_processing_results_json(const LidarOdometryParams& params, const fs::path& outwd, double elapsed_seconds)
{
    // Get current date and time
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto tm = *std::localtime(&time_t);

    // Format: YYYY-MM-DD_HH-MM
    std::ostringstream datetime_stream;
    datetime_stream << std::put_time(&tm, "%Y-%m-%d_%H-%M");
    std::string datetime_str = datetime_stream.str();

    // Create filename for processing results and complex data
    std::string json_filename = "HDMapping_results_" + params.software_version + "_" + datetime_str + ".json";
    fs::path json_path = outwd / json_filename;

    try
    {
        // Create JSON structure for processing results and complex data
        nlohmann::json results;

        // Processing metadata
        results["processing_info"]["software_version"] = params.software_version;
        results["processing_info"]["config_version"] = params.config_version;
        results["processing_info"]["build_date"] = params.build_date;
        results["processing_info"]["processing_date"] = datetime_str;
        results["processing_info"]["elapsed_time_seconds"] = elapsed_seconds;
        results["processing_info"]["elapsed_time_scope"] =
            params.run_report ? "odometry_wall_seconds_including_pauses" : "legacy_caller_supplied";
        results["processing_info"]["OS"] = system_info::getOSName();
        results["processing_info"]["CPU"] = system_info::getCPUName();
        results["processing_info"]["RAM"] = system_info::getTotalRAM();

        // Processing results and computed values
        results["trajectory_results"]["total_length_calculated"] = params.total_length_of_calculated_trajectory;
        results["trajectory_results"]["consecutive_distance"] = params.consecutive_distance;
        results["directory_info"]["current_output_dir"] = params.current_output_dir;
        results["directory_info"]["working_directory_preview"] = params.working_directory_preview;

        // Complex data structures that can't be easily loaded back as parameters
        // NDT grid parameters (read-only results)
        results["ndt_grid_indoor"]["bounding_box_min_X"] = params.in_out_params_indoor.bounding_box_min_X;
        results["ndt_grid_indoor"]["bounding_box_min_Y"] = params.in_out_params_indoor.bounding_box_min_Y;
        results["ndt_grid_indoor"]["bounding_box_min_Z"] = params.in_out_params_indoor.bounding_box_min_Z;
        results["ndt_grid_indoor"]["bounding_box_max_X"] = params.in_out_params_indoor.bounding_box_max_X;
        results["ndt_grid_indoor"]["bounding_box_max_Y"] = params.in_out_params_indoor.bounding_box_max_Y;
        results["ndt_grid_indoor"]["bounding_box_max_Z"] = params.in_out_params_indoor.bounding_box_max_Z;
        results["ndt_grid_indoor"]["resolution_X"] = params.in_out_params_indoor.resolution_X;
        results["ndt_grid_indoor"]["resolution_Y"] = params.in_out_params_indoor.resolution_Y;
        results["ndt_grid_indoor"]["resolution_Z"] = params.in_out_params_indoor.resolution_Z;
        results["ndt_grid_indoor"]["number_of_buckets"] = static_cast<int64_t>(params.in_out_params_indoor.number_of_buckets);

        results["ndt_grid_outdoor"]["bounding_box_min_X"] = params.in_out_params_outdoor.bounding_box_min_X;
        results["ndt_grid_outdoor"]["bounding_box_min_Y"] = params.in_out_params_outdoor.bounding_box_min_Y;
        results["ndt_grid_outdoor"]["bounding_box_min_Z"] = params.in_out_params_outdoor.bounding_box_min_Z;
        results["ndt_grid_outdoor"]["bounding_box_max_X"] = params.in_out_params_outdoor.bounding_box_max_X;
        results["ndt_grid_outdoor"]["bounding_box_max_Y"] = params.in_out_params_outdoor.bounding_box_max_Y;
        results["ndt_grid_outdoor"]["bounding_box_max_Z"] = params.in_out_params_outdoor.bounding_box_max_Z;
        results["ndt_grid_outdoor"]["resolution_X"] = params.in_out_params_outdoor.resolution_X;
        results["ndt_grid_outdoor"]["resolution_Y"] = params.in_out_params_outdoor.resolution_Y;
        results["ndt_grid_outdoor"]["resolution_Z"] = params.in_out_params_outdoor.resolution_Z;
        results["ndt_grid_outdoor"]["number_of_buckets"] = static_cast<int64_t>(params.in_out_params_outdoor.number_of_buckets);

        // Motion model correction (complex structure)
        results["motion_model_correction"]["om"] = params.motion_model_correction.om;
        results["motion_model_correction"]["fi"] = params.motion_model_correction.fi;
        results["motion_model_correction"]["ka"] = params.motion_model_correction.ka;

        // Transformation matrix (if needed for debugging)
        auto& m_g = params.m_g;
        for (int i = 0; i < 4; ++i)
        {
            for (int j = 0; j < 4; ++j)
            {
                results["transformation_matrix"][i][j] = m_g(i, j);
            }
        }

        // Save JSON file
        if (params.run_report)
        {
            const bool success = params.run_report->write(json_path, std::move(results));
            if (!success)
                params.run_report->fail("Could not save results JSON: " + json_path.string());
            return success;
        }
        std::ofstream file(json_path);
        if (file.is_open())
        {
            file << results.dump(4); // Pretty print with 4-space indentation
            file.close();
            std::cout << "Processing results saved to JSON file: " << json_path << std::endl;
            std::cout << "Processing time: " << fixed << std::setprecision(2) << elapsed_seconds << " [s]" << std::endl;
            return static_cast<bool>(file);
        }
        else
        {
            std::cerr << "Failed to create results JSON file: " << json_path << std::endl;
        }
    } catch (const std::exception& e)
    {
        std::cerr << "Error saving processing results to JSON file: " << e.what() << std::endl;
    }
    return false;
}

bool save_run_status_report(LidarOdometryParams& params, const fs::path& output, const std::string& status, const std::string& error)
{
    if (!params.run_report)
        return false;
    if (!error.empty())
        params.run_report->fail(error);
    params.run_report->finishOperation(status);
    std::error_code ec;
    fs::create_directories(output, ec);
    if (ec)
        return false;
    return save_processing_results_json(params, output, params.run_report->stageSeconds(RunReport::Stage::Odometry));
}

bool save_failed_run_report(LidarOdometryParams& params, const fs::path& output, const std::string& error)
{
    return save_run_status_report(params, output, "failed", error);
}
