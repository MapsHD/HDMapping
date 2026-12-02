#include "lidar_odometry.h"
#include "hdmapping_profiler.hpp"
#include "raw_cloud_loader.h"
#include "tbb/tbb.h"
#include <mutex>

#include <Core/system_info.hpp>
#include <Fusion.h>
#include <HDMapping/SessionPaths.h>
#if defined(__GLIBC__)
#include <malloc.h>
#endif

#include "spdlog/spdlog.h"

#include <functional>

namespace fs = std::filesystem;

// One metadata lookup per completed cache file, never per point or per rendered frame.
static bool save_cache_data(LidarOdometryParams& params, const std::string& path, const std::vector<Point3Di>& points)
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
            fs::path(path).filename().string().starts_with("session_chunk_") ? "export" : "initial",
            points.size() * (std::is_trivially_copyable_v<Point3Di> ? sizeof(Point3Di) : sizeof(Point3DiDisk)));
    return true;
}

//! Prints why compute_step_1 stopped and records it in the run report, whose errors the GUI shows. Returns false.
static bool step_1_failed(const LidarOdometryParams& params, const std::string& reason)
{
    std::cerr << reason << std::endl;
    if (params.run_report)
        params.run_report->fail(reason);
    return false;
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

//! Time span and sample count of one IMU file's samples.
static InputFileSpan imu_file_span(const std::string& file, const Imu& samples)
{
    InputFileSpan span{ file };
    for (const auto& sample : samples)
    {
        const double t = std::get<0>(sample).first;
        span.first = span.count == 0 ? t : std::min(span.first, t);
        span.last = span.count == 0 ? t : std::max(span.last, t);
        span.count++;
    }
    return span;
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
    std::sort(input_file_names.begin(), input_file_names.end());
    std::vector<std::string> csv_files, laz_files;
    std::string sn_file;
    std::string calibrationFile;

    std::cout << "Loading data..\n--------------\n";

    // --- Separate files by type
    for (const auto& fileName : input_file_names)
    {
        std::string ext = fs::path(fileName).extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

        if (ext == ".csv")
            csv_files.push_back(fileName);
        else if (ext == ".json")
        {
            std::string stem = fs::path(fileName).filename().stem().string(); // get filename without extension

            // skip files not related to calibration
            if (!stem.starts_with("status") && !stem.starts_with("cam0") && !stem.starts_with("cam1"))
                if (calibrationFile.empty())
                    calibrationFile = fileName;
                else
                    std::cout << "Unexpected JSON file found (" << fileName << "). Ignored..\n";
        }
        else if ((ext == ".laz") || (ext == ".las"))
            laz_files.push_back(fileName);
        else if (ext == ".mjc")
        {
            if (calibrationFile.empty())
                calibrationFile = fileName;
            else
                std::cout << "Unexpected calibration file found (" << fileName << "). Ignored.." << std::endl;
        }
        else if ((ext == ".sn") && sn_file.empty())
        {
            sn_file = fileName;
            std::cout << "Only using first SN file found\n";
        }
    }

    auto get4index = [](const std::string& path) -> std::string
    {
        auto s = fs::path(path).stem().string();
        return s.size() > 4 ? s.substr(s.size() - 4) : s;
    };

    for (size_t i = 0; i < laz_files.size(); i++)
    {
        std::string lfs = get4index(laz_files[i]);

        bool found = false;
        for (size_t j = 0; j < csv_files.size(); j++)
        {
            std::string cfs = get4index(csv_files[j]);
            if (lfs.compare(cfs) == 0)
            {
                found = true;
                break;
            }
        }

        if (!found)
        {
            std::cout << "\n!!! there is no CSV file for: " << laz_files[i] << " !!! \n\n";
        }
    }

    for (size_t i = 0; i < csv_files.size(); i++)
    {
        std::string lfs = get4index(csv_files[i]);

        bool found = false;
        for (size_t j = 0; j < laz_files.size(); j++)
        {
            std::string cfs = get4index(laz_files[j]);
            if (lfs.compare(cfs) == 0)
            {
                found = true;
                break;
            }
        }

        if (!found)
        {
            std::cout << "\n!!! there is no LAZ file for: " << csv_files[i] << " !!! \n\n";
        }
    }

    if (input_file_names.size() > 2)
    {
        std::string working_directory = fs::path(input_file_names.front()).parent_path().string();

        if (laz_files.size() != csv_files.size())
            std::cout << "!!! file number issue. continuing can lead to incomplete data!!!\n" << std::endl;

        // check if folder exists!
        if (!fs::exists(working_directory))
        {
            std::cerr << "Folder '" << working_directory << "' does not exist.\n";
            return false;
        }

        // --- Calibration and IMU setup
        const auto preloadedCalibration = MLvxCalib::GetCalibrationFromFile(calibrationFile);
        const std::string imuSnToUse = MLvxCalib::GetImuSnToUse(calibrationFile);
        const auto idToSn = MLvxCalib::GetIdToSnMapping(sn_file);

        // gate invalid calibration
        std::stringstream err;
        if (idToSn.size() > 1)
        {
            bool valid = true;
            for (const auto& [_, sn] : idToSn)
            {
                if (!preloadedCalibration.contains(sn))
                {
                    valid = false;
                    err << "Missing serial number from calibration file " << sn.c_str() << "\n";
                }
            }

            if (!valid)
            {
                err << "Data containst Lidars with those serial numbers :" << std::endl;
                for (const auto& [id, sn] : idToSn)
                {
                    err << " - " << id << " : " << sn.c_str() << "\n";
                }

                if (calibrationFile.empty())
                {
                    err << "But no calibration was given found\n";
                }
                else
                {
                    err << "Calibration file found : " << calibrationFile.c_str() << ", but contains following Lidars : \n";
                    for (const auto& [sn, _] : preloadedCalibration)
                    {
                        err << " - " << sn << "\n";
                    }
                }
                spdlog::error(err.str());
                throw std::runtime_error(err.str());
            }
        }

        if (!preloadedCalibration.empty())
        {
            std::cout << "Loaded calibration for:\n";
            for (const auto& [sn, _] : preloadedCalibration)
                std::cout << " -> " << sn << "\n";

            bool hasError = false;

            for (const auto& [id, sn] : idToSn)
            {
                if (preloadedCalibration.find(sn) == preloadedCalibration.end())
                {
                    std::cerr << "WRONG CALIBRATION FILE! THE SERIAL NUMBER SHOULD BE " << sn << "!!!\n";
                    hasError = true;
                }
            }

            if (!hasError && preloadedCalibration.find(imuSnToUse) == preloadedCalibration.end())
            {
                std::cerr << "MISSING CALIBRATION FOR imuSnToUse: " << imuSnToUse << "!!!\n";
                std::cerr << "Available serial numbers in calibration file are:\n";
                for (const auto& [snKey, _] : preloadedCalibration)
                    std::cerr << "  - " << snKey << "\n";

                hasError = true;
            }

            if (hasError)
            {
                std::cerr << "Press ENTER to exit...\n";
                std::cin.get();
                std::exit(EXIT_FAILURE);
            }
        }
        else
        {
            std::cout << "There is no calibration file in folder!" << std::endl;
            std::cout << "IGNORE THIS MESSAGE IF YOU ONLY HAVE 1 LiDAR" << std::endl;

            // example file for 2x LiDAR":
            /*
            {
                "calibration" : {
                    "47MDL9T0020193" : {
                        "identity" : "true"
                    },
                    "47MDL9S0020300" :
                        {
                            "order" : "ROW",
                            "inverted" : "TRUE",
                            "data" : [
                                0.999824, 0.00466397, -0.0181595, -0.00425984,
                                -0.0181478, -0.00254457, -0.999832, -0.151599,
                                -0.0047094, 0.999986, -0.00245948, -0.146408,
                                0, 0, 0, 1
                            ]
                        }
                },
                                "imuToUse" : "47MDL9T0020193"
            }*/
        }

        const int imuNumberToUse = MLvxCalib::GetImuIdToUse(idToSn, imuSnToUse);
        // --- Load IMU data (still sequential, could parallelize later)
        std::cout << "loading IMU data from 'imu****.csv' using ID " << imuNumberToUse << " from reference '" << sn_file << "' ..\n";

        std::size_t minSize = std::min(laz_files.size(), csv_files.size());
        // Each thread loads into its own local vector
        std::vector<Imu> imuChunks(minSize);

        tbb::parallel_for(
            tbb::blocked_range<size_t>(0, minSize),
            [&](const tbb::blocked_range<size_t>& range)
            {
                for (size_t i = range.begin(); i < range.end(); ++i)
                {
                    imuChunks[i] = load_imu(csv_files[i].c_str(), imuNumberToUse);
                }
            });

        for (size_t i = 0; i < minSize; ++i)
            fileSpans.imu.push_back(imu_file_span(csv_files[i], imuChunks[i]));

        // Merge all chunks sequentially at the end
        for (auto& chunk : imuChunks)
            imu_data.insert(imu_data.end(), std::make_move_iterator(chunk.begin()), std::make_move_iterator(chunk.end()));

        // Units with an external IMU (e.g. Murata) leave 'imu****.csv' header-only and log the IMU
        // into a subfolder, in files not aligned with the LiDAR chunks
        const fs::path murataImuDir = fs::path(working_directory) / "MURATA_IMU";
        if (imu_data.empty() && fs::is_directory(murataImuDir))
        {
            std::vector<std::string> murataFiles;
            for (const auto& entry : fs::directory_iterator(murataImuDir))
            {
                std::string ext = entry.path().extension().string();
                std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
                if (entry.is_regular_file() && ext == ".csv" && entry.file_size() > 0)
                    murataFiles.push_back(entry.path().string());
            }
            std::sort(murataFiles.begin(), murataFiles.end());
            std::cout << "no IMU data in 'imu****.csv', loading " << murataFiles.size() << " file(s) from '" << murataImuDir.string()
                      << "' ..\n";

            std::vector<Imu> murataChunks(murataFiles.size());
            tbb::parallel_for(
                size_t(0),
                murataFiles.size(),
                [&](size_t i)
                {
                    murataChunks[i] = load_imu(murataFiles[i], imuNumberToUse);
                });
            fileSpans.imu.clear();
            for (size_t i = 0; i < murataFiles.size(); ++i)
                fileSpans.imu.push_back(imu_file_span(murataFiles[i], murataChunks[i]));
            for (auto& chunk : murataChunks)
                imu_data.insert(imu_data.end(), std::make_move_iterator(chunk.begin()), std::make_move_iterator(chunk.end()));
        }

        // Sort once after merging
        std::sort(
            imu_data.begin(),
            imu_data.end(),
            [](const auto& a, const auto& b)
            {
                return std::get<0>(a).first < std::get<0>(b).first;
            });

        if (params.imu_offset_qw != 1.0 || params.imu_offset_qx != 0.0 || params.imu_offset_qy != 0.0 || params.imu_offset_qz != 0.0)
        {
            const Eigen::Quaterniond imu_offset(params.imu_offset_qw, params.imu_offset_qx, params.imu_offset_qy, params.imu_offset_qz);
            if (imu_offset.norm() < 1e-9)
            {
                std::cerr << "imu_offset quaternion (w x y z) is zero, it must describe a rotation\n";
                return false;
            }
            rotate_imu(imu_data, imu_offset);
            std::cout << "IMU readings rotated by offset quaternion (w x y z): " << params.imu_offset_qw << " " << params.imu_offset_qx
                      << " " << params.imu_offset_qy << " " << params.imu_offset_qz << "\n";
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

        // --- Precompute calibration once (major optimization)
        const auto combinedCalibration = MLvxCalib::CombineIntoCalibration(idToSn, preloadedCalibration);

        std::cout << "Loading point clouds (" << minSize << " files)..\n";
        std::cout << "total   - filter = kept\n-----------------------\n";

        if (debugMsg) // if true this will break parallelism
        {
            for (const auto& [id, calib] : combinedCalibration)
                std::cout << " id : " << id << "\n" << calib.matrix() << "\n";
        }

        pointsPerFile.resize(minSize);
        // the first file's points are dropped unless params.skip_first_file is off
        const size_t firstUsedFile = params.skip_first_file ? 1 : 0;

        // --- Working directories

        fs::path wdp = fs::path(working_directory) / "preview";
        params.working_directory_preview = wdp.string();
        const CacheLocation cache = current_cache_location(working_directory, params.session_cache_choice);
        params.working_directory_cache = new_run_cache_folder(cache, working_directory).string();
        if (params.run_report && cache.kind != CacheKind::DataFolder)
            params.run_report->addVolume(cache.base, "cache");

        params.raw_cloud_loader.reset();
        if (params.lazy_load_raw_clouds)
        {
            params.raw_cloud_loader = std::make_shared<RawCloudLoader>();
            auto& L = *params.raw_cloud_loader;
            // a reload (the GUI opening another folder) must not keep the previous session's clouds
            std::vector<std::vector<Point3Di>>(minSize).swap(pointsPerFile);
            const double inner = params.filter_threshold_xy_inner, outer = params.filter_threshold_xy_outer;
            L.files.assign(laz_files.begin(), laz_files.begin() + minSize);
            L.file_size.assign(minSize, 0);
            L.file_time.assign(minSize, fs::file_time_type{});
            const std::vector<std::string> files = L.files;
            L.load = [files, inner, outer, combinedCalibration](size_t i)
            {
                auto data = load_point_cloud(files[i].c_str(), true, inner, outer, combinedCalibration);
                std::sort(
                    data.begin(),
                    data.end(),
                    [](const Point3Di& a, const Point3Di& b)
                    {
                        return a.timestamp < b.timestamp;
                    });
                return data;
            };
            L.t_first.assign(minSize, 0.0);
            L.t_last.assign(minSize, 0.0);
            L.n.assign(minSize, 0);
            L.loaded.assign(minSize, 0);
            L.done.assign(minSize, 0);
            std::vector<std::vector<LidarGap>> gaps_in_file(minSize);
            tbb::parallel_for(
                std::min(firstUsedFile, minSize), // a skipped file's cloud is never used
                minSize,
                [&](size_t i)
                {
                    auto data = L.load(i);
                    // after the read: a cloud drive may report other metadata once it has downloaded the file
                    std::error_code ec;
                    L.file_size[i] = fs::file_size(L.files[i], ec);
                    L.file_time[i] = fs::last_write_time(L.files[i], ec);
                    L.n[i] = data.size();
                    if (!data.empty())
                    {
                        L.t_first[i] = data.front().timestamp;
                        L.t_last[i] = data.back().timestamp;
                    }
                    gaps_in_file[i] = find_lidar_gaps(data, kLidarGapWarningS);
                });
            report_lidar_gaps(L.files, firstUsedFile, gaps_in_file, L.t_first, L.t_last);
            for (size_t i = 0; i < minSize; ++i)
                fileSpans.laz.push_back({ L.files[i], L.t_first[i], L.t_last[i], L.n[i] });
            if (params.save_calibration_validation && minSize > 0) // as the eager load: the first file, then dropped
                write_calibration_validation(wdp, L.load(0), params);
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
        tbb::parallel_for(
            size_t(0),
            minSize,
            [&](size_t i)
            {
                const std::string& fn = laz_files[i];

                auto data = load_point_cloud(
                    fn.c_str(), true, params.filter_threshold_xy_inner, params.filter_threshold_xy_outer, combinedCalibration);

                std::sort(
                    data.begin(),
                    data.end(),
                    [](const Point3Di& a, const Point3Di& b)
                    {
                        return a.timestamp < b.timestamp;
                    });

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
        report_lidar_gaps(laz_files, firstUsedFile, gaps_in_file, t_first, t_last);
        for (size_t i = 0; i < minSize; ++i)
            fileSpans.laz.push_back({ laz_files[i], t_first[i], t_last[i], pointsPerFile[i].size() });

        if (params.skip_first_file && pointsPerFile.size() > 0)
            pointsPerFile.front().clear();

        // --- Summary
        size_t totalPoints = 0;
        for (const auto& pp : pointsPerFile)
            totalPoints += pp.size();

        std::cout << "TOTAL: " << totalPoints << "\n..loading finished.\n\n";
        return true;
    }
    else
    {
        std::cout << "Not enough files to continue: " << input_file_names.size() << std::endl;
        return false;
    }
}

void calculate_trajectory(Trajectory& trajectory, Imu& imu_data, LidarOdometryParams& params, bool debugMsg)
{
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Initialization);
    HDMAP_ZONE_SCOPE("calculate_trajectory");

    const float RAD_TO_DEG = 180.0f / static_cast<float>(M_PI);
    int counter = 1;

    std::cout << "start calculating trajectory.." << std::endl;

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
    params.initial_points.reserve(params.threshold_initial_points);

    auto& ppf = pointsPerFile;
    RawCloudLoader* loader = params.raw_cloud_loader.get();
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
    for (size_t fi = 0; fi < pointsPerFile.size(); fi++)
    {
        if (!lazy_ensure(loader, ppf, fi))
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

    const int n_iter = poses.size() / threshold;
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

        WorkerData& wd = worker_data.emplace_back(); // construct in-place
        wd.intermediate_trajectory.reserve(threshold);
        wd.intermediate_trajectory_motion_model.reserve(threshold);
        wd.intermediate_trajectory_timestamps.reserve(threshold);
        wd.imu_om_fi_ka.reserve(threshold);
        wd.raw_imu_data.reserve(threshold);

        const size_t start_idx = i * threshold;
        const size_t end_idx = (i + 1) * threshold;

        for (size_t idx = start_idx; idx < end_idx; idx++)
        {
            wd.intermediate_trajectory.emplace_back(poses[idx]);
            wd.intermediate_trajectory_motion_model.emplace_back(poses[idx]);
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
            const double t1 = wd.intermediate_trajectory_timestamps[wd.intermediate_trajectory_timestamps.size() - 1].first;
            for (size_t index = 0; index < pointsPerFile.size(); index++)
            {
                if (L.n[index] == 0)
                    continue;
                if (L.t_last[index] < t0) // every later chunk starts later still: never read again
                    lazy_release(loader, ppf, index);
                else if (L.t_first[index] < t1) // may hold points in [t0, t1): load; the search below decides
                {
                    if (!lazy_ensure(loader, ppf, index))
                        return step_1_failed(params, loader->error);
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
                wd.intermediate_trajectory_timestamps[wd.intermediate_trajectory_timestamps.size() - 1].first,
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
            double ts_step = (wd.intermediate_trajectory_timestamps[wd.intermediate_trajectory_timestamps.size() - 1].first -
                              wd.intermediate_trajectory_timestamps[0].first) /
                points.size();

            for (size_t pp = 0; pp < points.size(); pp++)
                points[pp].timestamp = ts_begin + pp * ts_step;
        }

        for (size_t k = 0; k < points.size(); k++)
        {
            Point3Di& p = points[k];
            auto lower = std::lower_bound(
                wd.intermediate_trajectory_timestamps.begin(),
                wd.intermediate_trajectory_timestamps.end(),
                p.timestamp,
                [](std::pair<double, double> lhs, double rhs) -> bool
                {
                    return lhs.first < rhs;
                });
            // p.index_pose = std::distance(wd.intermediate_trajectory_timestamps.begin(), lower);

            int index_pose = std::distance(wd.intermediate_trajectory_timestamps.begin(), lower) - 1;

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
            std::vector<Point3Di> intermediate_points;

            if (params.decimation > 0.0 && points.size() > 1000)
                intermediate_points = decimate(points, params.decimation, params.decimation, params.decimation);

            std::string original_points_cache_filename = "original_points_" + std::to_string(worker_data.size()) + ".cache";
            wd.original_points_cache_file_name = wdp_cache / original_points_cache_filename;

            if (!save_cache_data(params, wd.original_points_cache_file_name.string(), points))
            {
                std::cout << "problem with save_vector_data file '" << wd.original_points_cache_file_name.string() << "'" << std::endl;
                std::cout << __FILE__ << " " << __LINE__ << std::endl;
                return false;
            }

            std::string intermediate_points_cache_filename = "intermediate_points_" + std::to_string(worker_data.size()) + ".cache";
            wd.intermediate_points_cache_file_name = wdp_cache / intermediate_points_cache_filename;

            if (intermediate_points.size() > 0)
            {
                if (!save_cache_data(params, wd.intermediate_points_cache_file_name.string(), intermediate_points))
                    return false;
            }
            else // ensure we always have intermediate points
            {
                if (!save_cache_data(params, wd.intermediate_points_cache_file_name.string(), points))
                    return false;
            }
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

    if (params.run_report)
        params.run_report->cachePrepared();
    params.m_g = worker_data[0].intermediate_trajectory[0];
    return true;
}

void run_consistency(std::vector<WorkerData>& worker_data, const LidarOdometryParams& params)
{
    RunReport::Scope timing(params.run_report.get(), RunReport::Stage::Consistency);
    std::cout << "Point cloud consistency and trajectory smoothness START" << std::endl;
    for (int i = 0; i < params.num_constistency_iter; i++)
    {
        std::cout << "Iteration " << i + 1 << " of " << params.num_constistency_iter << std::endl;
        for (int ii = 0; ii < worker_data.size(); ii++)
        {
            worker_data[ii].intermediate_trajectory_motion_model = worker_data[ii].intermediate_trajectory;
        }
        if (!params.use_mutliple_gaussian)
        {
            Consistency(worker_data, params);
        }
        else
        {
            Consistency2(worker_data, params);
        }
    }
    std::cout << "Point cloud consistency and trajectory smoothness FINISHED" << std::endl;
    timing.finish();
    if (params.run_report)
        params.run_report->finishOperation();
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

    std::vector<Point3Di> original_points_to_save;
    int original_points_to_save_counter = 0;
    for (int i = 0; i < worker_data.size(); i++)
    {
        std::vector<Point3Di> original_points; // = worker_data[i].load_points(worker_data[i].original_points_cache_file_name);
        if (!load_vector_data(worker_data[i].original_points_cache_file_name.string(), original_points))
        {
            if (params.run_report)
                params.run_report->fail("Cannot read export cache");
            std::cout << "problem with load_vector_data file '" << worker_data[i].original_points_cache_file_name.string() << "'"
                      << std::endl;
            return false;
        }

        if (i % 1000 == 0)
        {
            std::cout << "processing worker_data " << (i + 1) << "/" << static_cast<int>(worker_data.size()) << " \n";
        }
        auto tmp_data = original_points;
        point_sizes_per_chunk.push_back(tmp_data.size());
        /*// filter data
        std::vector<Point3Di> filtered_local_point_cloud;
        for (auto &t : tmp_data)
        {
            auto pp = worker_data[i].intermediate_trajectory[t.index_pose].inverse() * t.point;
            if(pp.norm() > threshould_output_filter){
                filtered_local_point_cloud.push_back(t);
            }
        }
        tmp_data = filtered_local_point_cloud;*/
        for (auto& t : tmp_data)
        {
            t.index_pose += pose_offset;
        }

        wd.intermediate_trajectory.insert(
            std::end(wd.intermediate_trajectory),
            std::begin(worker_data[i].intermediate_trajectory),
            std::end(worker_data[i].intermediate_trajectory));

        wd.intermediate_trajectory_timestamps.insert(
            std::end(wd.intermediate_trajectory_timestamps),
            std::begin(worker_data[i].intermediate_trajectory_timestamps),
            std::end(worker_data[i].intermediate_trajectory_timestamps));

        original_points_to_save.insert(std::end(original_points_to_save), std::begin(tmp_data), std::end(tmp_data));

        wd.imu_om_fi_ka.insert(std::end(wd.imu_om_fi_ka), std::begin(worker_data[i].imu_om_fi_ka), std::end(worker_data[i].imu_om_fi_ka));
        pose_offset += worker_data[i].intermediate_trajectory.size();

        counter++;
        if (counter > 50)
        {
            std::filesystem::path path = params.working_directory_cache;
            // path /= "cache";
            std::string fn = "session_chunk_" + std::to_string(original_points_to_save_counter) + ".cache";
            path /= fn;
            wd.original_points_to_save_cache_file_name = path;

            std::cout << "original_points_to_save_cache_file_name " << path.string() << std::endl;

            if (!save_cache_data(params, wd.original_points_to_save_cache_file_name.string(), original_points_to_save))
            {
                std::cout << "problem with save_vector_data for file '" << wd.original_points_to_save_cache_file_name.string() << "'"
                          << std::endl;
                std::cout << __FILE__ << " " << __LINE__ << std::endl;
                return false;
            }

            original_points_to_save_counter++;

            worker_data_concatenated.push_back(wd);
            wd.intermediate_trajectory.clear();
            wd.intermediate_trajectory_timestamps.clear();
            original_points_to_save.clear();
            wd.imu_om_fi_ka.clear();

            counter = 0;
            pose_offset = 0;
        }
    }

    if (counter > params.min_counter_concatenated_trajectory_nodes)
    {
        std::filesystem::path path = params.working_directory_cache;
        // path /= "cache";
        std::string fn = "session_chunk_" + std::to_string(original_points_to_save_counter) + ".cache";
        path /= fn;
        wd.original_points_to_save_cache_file_name = path;

        std::cout << "original_points_to_save_cache_file_name " << path.string() << std::endl;

        if (!save_cache_data(params, wd.original_points_to_save_cache_file_name.string(), original_points_to_save))
        {
            std::cout << "problem with save_vector_data for file '" << wd.original_points_to_save_cache_file_name.string() << "'"
                      << std::endl;
            std::cout << __FILE__ << " " << __LINE__ << std::endl;
            return false;
        }

        original_points_to_save_counter++;

        worker_data_concatenated.push_back(wd);
    }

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

    std::vector<Eigen::Affine3d> m_poses;
    std::vector<std::string> file_names;
    std::vector<std::vector<int>> index_poses;
    for (int i = 0; i < worker_data_concatenated.size(); i++)
    {
        std::cout << "------------------------" << std::endl;
        fs::path path(outwd);
        std::string filename = ("scan_lio_" + std::to_string(i) + ".laz");
        path /= filename;
        std::cout << "saving to: " << path << std::endl;
        std::vector<int> index_poses_i;

        std::vector<Eigen::Vector3d> global_pointcloud;
        std::vector<unsigned short> intensity;
        std::vector<double> timestamps;
        std::vector<std::array<uint8_t, 3>> colors;

        std::vector<Point3Di> original_points_to_save; // = worker_data[i].load_points(worker_data[i].original_points_cache_file_name);
        if (!load_vector_data(worker_data_concatenated[i].original_points_to_save_cache_file_name.string(), original_points_to_save))
        {
            if (params.run_report)
                params.run_report->fail("Cannot read export cache");
            std::cout << "problem with load_vector_data file '"
                      << worker_data_concatenated[i].original_points_to_save_cache_file_name.string() << "'" << std::endl;
            std::cout << __FILE__ << " " << __LINE__ << std::endl;
            return false;
        }

        points_to_vector(
            original_points_to_save,
            worker_data_concatenated[i].intermediate_trajectory,
            params.threshould_output_filter,
            &index_poses_i,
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
        success =
            exportLaz(path.string(), global_pointcloud, intensity, timestamps, 0.0, 0.0, 0.0, nullptr, has_colors ? &colors : nullptr) &&
            success;

        if (params.save_index_pose)
        {
            index_poses.push_back(index_poses_i);
        }

        m_poses.push_back(worker_data_concatenated[i].intermediate_trajectory[0]);
        file_names.push_back(filename);

        // save trajectory
        std::string trajectory_filename = ("trajectory_lio_" + std::to_string(i) + ".csv");
        fs::path pathtrj(outwd);
        pathtrj /= trajectory_filename;
        std::cout << "saving to: " << pathtrj << std::endl;

        ///
        std::ofstream outfile;
        outfile.open(pathtrj);
        if (!outfile.good())
        {
            std::cout << "can not save file: " << pathtrj << std::endl;
            return false;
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
        success = static_cast<bool>(outfile) && success;
        //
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
