#include "lidar_odometry_utils.h"
#include "csv.hpp"
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <regex>
#include <system_error>
#include <tbb/enumerable_thread_specific.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_for_each.h>
#include <tbb/parallel_invoke.h>

#include <Core/hash_utils.h>

#include <spdlog/spdlog.h>

namespace fs = std::filesystem;

std::vector<uint32_t> decimate_indices(const std::vector<Point3Di>& points, double bucket_x, double bucket_y, double bucket_z)
{
    Eigen::Vector3d b(bucket_x, bucket_y, bucket_z);
    std::vector<uint32_t> out;

    std::vector<PointCloud::PointBucketIndexPair> ip;
    ip.resize(points.size());
    out.reserve(points.size());

    for (int i = 0; i < points.size(); i++)
    {
        ip[i].index_of_point = i;
        ip[i].index_of_bucket = get_rgd_index_3d(points[i].point, b);
    }
    std::sort(
        ip.begin(),
        ip.end(),
        [](const PointCloud::PointBucketIndexPair& a, const PointCloud::PointBucketIndexPair& b)
        {
            return a.index_of_bucket < b.index_of_bucket;
        });

    if (ip.size() != 0)
        out.emplace_back(ip[0].index_of_point);

    for (int i = 1; i < ip.size(); i++)
        if (ip[i - 1].index_of_bucket != ip[i].index_of_bucket)
            out.emplace_back(ip[i].index_of_point);

    return out;
}

std::vector<Point3Di> decimate(const std::vector<Point3Di>& points, double bucket_x, double bucket_y, double bucket_z)
{
    const std::vector<uint32_t> indices = decimate_indices(points, bucket_x, bucket_y, bucket_z);
    std::vector<Point3Di> out;
    out.reserve(indices.size());
    for (const uint32_t index : indices)
        out.emplace_back(points[index]);
    return out;
}

void limit_covariance(Eigen::Matrix3d& io_cov)
{
    return;

    Eigen::EigenSolver<Eigen::Matrix3d> eigensolver;
    eigensolver.compute(io_cov);

    Eigen::Vector3d eigenValues = eigensolver.eigenvalues().real();
    Eigen::Matrix3d eigenVectors = eigensolver.eigenvectors().real();

    for (int k = 0; k < 3; ++k)
    {
        eigenValues(k) = std::max(eigenValues(k), 0.0001);
    }

    Eigen::DiagonalMatrix<double, 3> diagonal_matrix(eigenValues(0), eigenValues(1), eigenValues(2));

    io_cov = eigenVectors * diagonal_matrix * eigenVectors.inverse();
}

void update_rgd(
    const NDT::GridParameters& rgd_params,
    NDTBucketMapType& buckets,
    const std::vector<Point3Di>& points_global,
    const Eigen::Vector3d& viewport,
    size_t* lookup_count)
{
    update_rgd_ray(rgd_params, buckets, points_global, viewport, lookup_count, points_global.size() < 100000);
}

// Casts rays from the points to the viewport in parallel, counting hits as if each was cast right after adding its point.
static void cast_rays(
    NDTBucketMapType& buckets,
    const std::vector<Point3Di>& points_global,
    const Eigen::Vector3d& viewport,
    const Eigen::Vector3d& bucket_size,
    size_t buckets_before,
    const std::vector<int>& added_by_point)
{
    constexpr char max_hits = 30;
    const double step = bucket_size.norm();
    tbb::enumerable_thread_specific<std::vector<NDT::Bucket*>> hits_per_thread;

    tbb::parallel_for(
        tbb::blocked_range<size_t>(0, points_global.size()),
        [&](const tbb::blocked_range<size_t>& range)
        {
            auto& hits = hits_per_thread.local();
            for (size_t i = range.begin(); i != range.end(); ++i)
            {
                const Eigen::Vector3d& point = points_global[i].point;
                Eigen::Vector3d direction = viewport - point;
                const int steps = static_cast<int>(std::ceil(direction.norm() / step)) - 1;
                direction.normalize();

                // starts two steps from the point, to leave the surface it lies on alone
                for (int j = 1; j < steps; ++j)
                {
                    const Eigen::Vector3d sample = point + direction * (step * (j + 1));
                    const auto it = buckets.find(get_rgd_index_3d(sample, bucket_size));
                    if (it == buckets.end() || it->second.number_of_hits >= max_hits)
                        continue;

                    const size_t bucket = static_cast<size_t>(it - buckets.begin());
                    if (bucket >= buckets_before && static_cast<size_t>(added_by_point[bucket - buckets_before]) > i)
                        continue; // added by a later point

                    hits.push_back(&it->second);
                }
            }
        });

    for (const auto& hits : hits_per_thread)
        for (NDT::Bucket* bucket : hits)
            if (bucket->number_of_hits < max_hits)
                bucket->number_of_hits++;
}

// update_rgd with the ray-cast decision made by the caller: a buffer streamed in chunks takes the decision its
// WHOLE size would have taken, so the buckets are the ones the whole buffer at once would have produced.
void update_rgd_ray(
    const NDT::GridParameters& rgd_params,
    NDTBucketMapType& buckets,
    const std::vector<Point3Di>& points_global,
    const Eigen::Vector3d& viewport,
    size_t* lookup_count,
    bool ray_cast)
{
    Eigen::Vector3d b(rgd_params.resolution_X, rgd_params.resolution_Y, rgd_params.resolution_Z);

    // buckets are appended to the map in order: bucket buckets_before + k was added by point added_by_point[k]
    const size_t buckets_before = buckets.size();
    std::vector<int> added_by_point;

    for (int i = 0; i < points_global.size(); i++)
    {
        const size_t buckets_before_point = buckets.size();
        auto index_of_bucket = get_rgd_index_3d(points_global[i].point, b);

        auto bucket_it = buckets.find(index_of_bucket);
        if (lookup_count)
            ++(*lookup_count);

        if (bucket_it != buckets.end())
        {
            if (bucket_it->second.number_of_points != -1)
            {
                auto& this_bucket = bucket_it->second;
                this_bucket.number_of_points++;
                this_bucket.intensity += (points_global[i].intensity - this_bucket.intensity) / this_bucket.number_of_points;
                const auto& curr_mean = points_global[i].point;
                const auto& mean = this_bucket.mean;
                // buckets[index_of_bucket].mean += (mean - curr_mean) / buckets[index_of_bucket].number_of_points;

                auto mean_diff = mean - curr_mean;
                Eigen::Matrix3d cov_update;
                cov_update.row(0) = mean_diff.x() * mean_diff;
                cov_update.row(1) = mean_diff.y() * mean_diff;
                cov_update.row(2) = mean_diff.z() * mean_diff;

                // this_bucket.cov = this_bucket.cov * (this_bucket.number_of_points - 1) / this_bucket.number_of_points +
                //                   cov_update * (this_bucket.number_of_points - 1) / (this_bucket.number_of_points *
                //                   this_bucket.number_of_points);

                if (this_bucket.number_of_points == 2)
                {
                    this_bucket.cov = this_bucket.cov * (this_bucket.number_of_points - 1) / this_bucket.number_of_points +
                        cov_update * (this_bucket.number_of_points - 1) / (this_bucket.number_of_points * this_bucket.number_of_points);
                    this_bucket.cov_inverse = this_bucket.cov.inverse();

                    // limit_covariance(this_bucket.cov);
                }

                if (this_bucket.number_of_points == 3)
                {
                    this_bucket.cov = this_bucket.cov * (this_bucket.number_of_points - 1) / this_bucket.number_of_points +
                        cov_update * (this_bucket.number_of_points - 1) / (this_bucket.number_of_points * this_bucket.number_of_points);
                    this_bucket.cov_inverse = this_bucket.cov.inverse();
                    // limit_covariance(this_bucket.cov);
                    //  calculate normal vector
                    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(this_bucket.cov, Eigen::ComputeEigenvectors);
                    Eigen::Matrix3d eigenVectorsPCA = eigen_solver.eigenvectors();

                    Eigen::Vector3d nv = eigenVectorsPCA.col(1).cross(eigenVectorsPCA.col(2));
                    nv.normalize();

                    // flip towards viewport
                    if (nv.dot(viewport - this_bucket.mean) < 0.0)
                    {
                        nv *= -1.0;
                    }
                    this_bucket.normal_vector = nv;
                }

                if (this_bucket.number_of_points > 3)
                {
                    Eigen::Vector3d& nv = this_bucket.normal_vector;

                    if (nv.dot(viewport - this_bucket.mean) >= 0.0)
                    {
                        this_bucket.cov = this_bucket.cov * (this_bucket.number_of_points - 1) / this_bucket.number_of_points +
                            cov_update * (this_bucket.number_of_points - 1) / (this_bucket.number_of_points * this_bucket.number_of_points);
                        this_bucket.cov_inverse = this_bucket.cov.inverse();
                        // limit_covariance(this_bucket.cov);
                    }
                }
            }
        }
        else
        {
            NDT::Bucket bucket_to_add;
            bucket_to_add.mean = points_global[i].point;
            bucket_to_add.cov = Eigen::Matrix3d::Identity() * 0.03 * 0.03; // ToDo move to params
            bucket_to_add.cov_inverse = bucket_to_add.cov.inverse();
            bucket_to_add.number_of_points = 1;
            bucket_to_add.intensity = points_global[i].intensity;
            buckets.emplace(index_of_bucket, bucket_to_add);

            /*Eigen::Vector3d direction = points_global[i].point - viewport;
            direction.normalize();

            double bucket_norm = b.norm();

            Eigen::Vector3d b_front = points_global[i].point - direction * bucket_norm * j;
            NDT::Bucket bucket_to_add_front;
            bucket_to_add_front.mean = b_front;
            bucket_to_add_front.cov = Eigen::Matrix3d::Identity() * 0.03 * 0.03; // ToDo move to params
            bucket_to_add_front.cov_inverse = bucket_to_add_front.cov.inverse();
            bucket_to_add_front.number_of_points = -1; // mark as in front of real bucket
            auto index_of_bucket_front = get_rgd_index_3d(b_front, b);
            buckets.emplace(index_of_bucket_front, bucket_to_add_front);
            if(lookup_count)
                ++(*lookup_count);

            Eigen::Vector3d b_back = points_global[i].point + direction * bucket_norm * j;
            NDT::Bucket bucket_to_add_back;
            bucket_to_add_back.mean = b_back;
            bucket_to_add_back.cov = Eigen::Matrix3d::Identity() * 0.03 * 0.03; // ToDo move to params
            bucket_to_add_back.cov_inverse = bucket_to_add_back.cov.inverse();
            bucket_to_add_back.number_of_points = -1; // mark as in front of real bucket
            auto index_of_bucket_back = get_rgd_index_3d(b_back, b);
            buckets.emplace(index_of_bucket_back, bucket_to_add_back);
            if (lookup_count)
                ++(*lookup_count);*/
        }

        if (ray_cast && buckets.size() != buckets_before_point)
            added_by_point.push_back(i);
    }

    if (ray_cast)
        cast_rays(buckets, points_global, viewport, b, buckets_before, added_by_point);
}

void update_rgd_hierarchy(
    const NDT::GridParameters& rgd_params_indoor,
    NDTBucketMapType& buckets_indoor,
    const std::vector<Point3Di>& points_global,
    const Eigen::Vector3d& viewport,
    const NDT::GridParameters& rgd_params_outdoor,
    NDTBucketMapType& buckets_outdoor,
    LookupStats& stats)
{
    update_rgd_hierarchy_ray(
        rgd_params_indoor,
        buckets_indoor,
        points_global,
        viewport,
        rgd_params_outdoor,
        buckets_outdoor,
        stats,
        points_global.size() < 100000);
}

void update_rgd_hierarchy_ray(
    const NDT::GridParameters& rgd_params_indoor,
    NDTBucketMapType& buckets_indoor,
    const std::vector<Point3Di>& points_global,
    const Eigen::Vector3d& viewport,
    const NDT::GridParameters& rgd_params_outdoor,
    NDTBucketMapType& buckets_outdoor,
    LookupStats& stats,
    bool ray_cast)
{
    tbb::parallel_invoke(
        [&]()
        {
            update_rgd_ray(rgd_params_indoor, buckets_indoor, points_global, viewport, &stats.indoor_lookups, ray_cast);
        },
        [&]()
        {
            update_rgd_ray(rgd_params_outdoor, buckets_outdoor, points_global, viewport, &stats.outdoor_lookups, ray_cast);
        });
}

void update_rgd_spherical_coordinates(
    const NDT::GridParameters& rgd_params,
    NDTBucketMapType& buckets,
    const std::vector<Point3Di>& points_global,
    const std::vector<Eigen::Vector3d>& points_global_spherical)
{
    Eigen::Vector3d b(rgd_params.resolution_X, rgd_params.resolution_Y, rgd_params.resolution_Z);

    for (int i = 0; i < points_global.size(); i++)
    {
        auto index_of_bucket = get_rgd_index_3d(points_global_spherical[i], b);

        auto bucket_it = buckets.find(index_of_bucket);

        if (bucket_it != buckets.end())
        {
            auto& this_bucket = bucket_it->second;
            this_bucket.number_of_points++;
            this_bucket.intensity += (points_global[i].intensity - this_bucket.intensity) / this_bucket.number_of_points;
            const auto& curr_mean = points_global[i].point;
            const auto& mean = this_bucket.mean;
            // buckets[index_of_bucket].mean += (mean - curr_mean) / buckets[index_of_bucket].number_of_points;

            auto mean_diff = mean - curr_mean;
            Eigen::Matrix3d cov_update;
            cov_update.row(0) = mean_diff.x() * mean_diff;
            cov_update.row(1) = mean_diff.y() * mean_diff;
            cov_update.row(2) = mean_diff.z() * mean_diff;

            // this_bucket.cov = this_bucket.cov * (this_bucket.number_of_points - 1) / this_bucket.number_of_points +
            //                   cov_update * (this_bucket.number_of_points - 1) / (this_bucket.number_of_points *
            //                   this_bucket.number_of_points);

            if (this_bucket.number_of_points == 2)
            {
                this_bucket.cov = this_bucket.cov * (this_bucket.number_of_points - 1) / this_bucket.number_of_points +
                    cov_update * (this_bucket.number_of_points - 1) / (this_bucket.number_of_points * this_bucket.number_of_points);
                this_bucket.cov_inverse = this_bucket.cov.inverse();
                // limit_covariance(this_bucket.cov);
            }

            if (this_bucket.number_of_points >= 3)
            {
                this_bucket.cov = this_bucket.cov * (this_bucket.number_of_points - 1) / this_bucket.number_of_points +
                    cov_update * (this_bucket.number_of_points - 1) / (this_bucket.number_of_points * this_bucket.number_of_points);
                this_bucket.cov_inverse = this_bucket.cov.inverse();
                // limit_covariance(this_bucket.cov);
                //  calculate normal vector
                // Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen_solver(this_bucket.cov, Eigen::ComputeEigenvectors);
                // Eigen::Matrix3d eigenVectorsPCA = eigen_solver.eigenvectors();

                // Eigen::Vector3d nv = eigenVectorsPCA.col(1).cross(eigenVectorsPCA.col(2));
                // nv.normalize();

                // flip towards viewport
                // if (nv.dot(viewport - this_bucket.mean) < 0.0)
                //{
                //    nv *= -1.0;
                //}
                // this_bucket.normal_vector = nv;
            }

            // if (this_bucket.number_of_points > 3)
            //{
            // Eigen::Vector3d &nv = this_bucket.normal_vector;

            // if (nv.dot(viewport - this_bucket.mean) >= 0.0)
            //{
            //         this_bucket.cov = this_bucket.cov * (this_bucket.number_of_points - 1) / this_bucket.number_of_points +
            //                           cov_update * (this_bucket.number_of_points - 1) / (this_bucket.number_of_points *
            //                           this_bucket.number_of_points);
            // limit_covariance(this_bucket.cov);
            // }
            // }
        }
        else
        {
            NDT::Bucket bucket_to_add;
            bucket_to_add.mean = points_global[i].point;
            bucket_to_add.cov = Eigen::Matrix3d::Identity() * 0.03 * 0.03;
            bucket_to_add.cov_inverse = bucket_to_add.cov.inverse();
            bucket_to_add.number_of_points = 1;
            bucket_to_add.intensity = points_global[i].intensity;
            buckets.emplace(index_of_bucket, bucket_to_add);
        }
    }
}

bool save_poses(const std::string& file_name, const std::vector<Eigen::Affine3d>& m_poses, const std::vector<std::string>& filenames)
{
    std::ofstream outfile;
    outfile.open(file_name);
    if (!outfile.good())
    {
        std::cout << "can not save file: '" << file_name << "'" << std::endl;
        std::cout << "if You can see only '' it means there is no filename assigned to poses, please read manual or contact me "
                     "januszbedkowski@gmail.com"
                  << std::endl;
        std::cout << "To assign filename to poses please use following two buttons in multi_view_tls_registration_step_2" << std::endl;
        std::cout << "1: update initial poses from RESSO file" << std::endl;
        std::cout << "2: update poses from RESSO file" << std::endl;
        return false;
    }

    outfile << m_poses.size() << std::endl;
    for (size_t i = 0; i < m_poses.size(); i++)
    {
        outfile << filenames[i] << std::endl;
        outfile << m_poses[i](0, 0) << " " << m_poses[i](0, 1) << " " << m_poses[i](0, 2) << " " << m_poses[i](0, 3) << std::endl;
        outfile << m_poses[i](1, 0) << " " << m_poses[i](1, 1) << " " << m_poses[i](1, 2) << " " << m_poses[i](1, 3) << std::endl;
        outfile << m_poses[i](2, 0) << " " << m_poses[i](2, 1) << " " << m_poses[i](2, 2) << " " << m_poses[i](2, 3) << std::endl;
        outfile << "0 0 0 1" << std::endl;
    }
    outfile.close();

    return static_cast<bool>(outfile);
}

std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>> load_imu(const std::string& imu_file, int imuToUse)
{
    std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>> all_data;

    csv::CSVFormat format;
    format.delimiter({ ' ', ',', '\t' });

    try
    {
        csv::CSVReader reader(imu_file, format);

        const auto columns = reader.get_col_names();
        const std::set<std::string> columnsSet(columns.begin(), columns.end());

        // mandatory columns
        const bool hasTsColumn = columnsSet.contains("timestamp");
        const bool hasGyrosColumns = columnsSet.contains("gyroX") && columnsSet.contains("gyroY") && columnsSet.contains("gyroZ");
        const bool hasAccsColumns = columnsSet.contains("accX") && columnsSet.contains("accY") && columnsSet.contains("accZ");

        // optional
        const bool hasImuIdColumn = columnsSet.contains("imuId");
        const bool hasUnixTimestampColumn = columnsSet.contains("timestampUnix");

        // check if legacy
        bool is_legacy = true;
        if (hasTsColumn)
        {
            is_legacy = false;
            if (!hasAccsColumns && !hasGyrosColumns && !hasUnixTimestampColumn)
            {
                std::cerr << "Input csv file is missing one of the mandatory columns :\n";
                std::cerr << "timestamp,timestampUnix,gyroX,gyroY,gyroZ,accX,accY,accZ";
                return all_data;
            }
        }

        if (!is_legacy)
        {
            // check if all needed columns are in csv
            // a row with a field that is not a number (e.g. nan) is skipped, so that it does not drop the rest of the file;
            // rows with a wrong number of fields are dropped by csv-parser before this loop and are not counted
            size_t rows = 0;
            size_t skippedRows = 0;
            size_t firstSkippedRow = 0;
            std::string firstSkippedError;
            for (auto row : reader)
            {
                rows++;
                try
                {
                    int imu_id = -1;
                    if (hasImuIdColumn)
                    {
                        imu_id = row["imuId"].get<int>();
                    }
                    if (imu_id < 0 || imuToUse == imu_id)
                    {
                        double timestamp = row["timestamp"].get<double>();
                        double timestampUnix = row["timestampUnix"].get<double>();
                        Eigen::Vector3f gyr(row["gyroX"].get<float>(), row["gyroY"].get<float>(), row["gyroZ"].get<float>());
                        Eigen::Vector3f acc(row["accX"].get<float>(), row["accY"].get<float>(), row["accZ"].get<float>());
                        all_data.emplace_back(std::pair(timestamp / 1e9, timestampUnix / 1e9), gyr, acc);
                    }
                } catch (const std::runtime_error& e)
                {
                    if (skippedRows++ == 0)
                    {
                        firstSkippedRow = rows;
                        firstSkippedError = e.what();
                    }
                }
            }
            if (skippedRows > 0)
            {
                std::cout << "load_imu warning for file: '" << imu_file << "': skipped " << skippedRows << " of " << rows
                          << " rows, first: row " << firstSkippedRow << " after the header (" << firstSkippedError << ")" << std::endl;
            }
        }
        if (is_legacy)
        {
            std::ifstream myfile(imu_file);
            if (myfile.is_open())
            {
                // a row whose 7 values cannot be read is skipped, so that it is not filled with whatever the previous row left in `data`
                // (the end of the file is no longer read as one more, empty row); blank lines are not rows
                size_t rows = 0;
                size_t skippedRows = 0;
                size_t firstSkippedRow = 0;
                std::string line;
                while (std::getline(myfile, line))
                {
                    if (line.find_first_not_of(" \t\r") == std::string::npos)
                    {
                        continue;
                    }
                    rows++;
                    double data[7];
                    double timestampUnix = 0.0;
                    int imuId = 0;
                    std::istringstream iss(line);
                    if (!(iss >> data[0] >> data[1] >> data[2] >> data[3] >> data[4] >> data[5] >> data[6]))
                    {
                        if (skippedRows++ == 0)
                        {
                            firstSkippedRow = rows;
                        }
                        continue;
                    }
                    if (!iss.eof())
                    {
                        iss >> imuId;
                    }
                    if (!iss.eof())
                    {
                        iss >> timestampUnix;
                    }

                    if (data[0] > 0 && imuId == imuToUse)
                    {
                        Eigen::Vector3f gyr(static_cast<float>(data[1]), static_cast<float>(data[2]), static_cast<float>(data[3]));
                        Eigen::Vector3f acc(static_cast<float>(data[4]), static_cast<float>(data[5]), static_cast<float>(data[6]));

                        all_data.emplace_back(std::pair(data[0] / 1e9, timestampUnix / 1e9), gyr, acc);
                    }
                }
                if (skippedRows > 0)
                {
                    std::cout << "load_imu warning for file: '" << imu_file << "': skipped " << skippedRows << " of " << rows
                              << " rows, first: row " << firstSkippedRow << " (the 7 values could not be read)" << std::endl;
                }
                myfile.close();
            }
        }
    } catch (const std::system_error&)
    {
        throw; // the file could not be read (e.g. a network or cloud drive failed): stop rather than lose its IMU data
    } catch (const std::exception& e)
    {
        std::cout << "load_imu error for file: '" << imu_file << "'" << e.what() << std::endl;
        // return all_data;
    }

    return all_data;
}

std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>> average_imu_to_rate(
    const std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>>& imu, double target_rate_hz)
{
    if (target_rate_hz <= 0.0 || imu.empty())
        return imu;

    const double t0 = std::get<0>(imu.front()).first;
    const auto bin_of = [&](size_t i)
    {
        return static_cast<int64_t>(std::floor((std::get<0>(imu[i]).first - t0) * target_rate_hz));
    };

    std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>> averaged;
    averaged.reserve(imu.size());
    for (size_t begin = 0; begin < imu.size();)
    {
        const int64_t bin = bin_of(begin);
        size_t end = begin + 1;
        while (end < imu.size() && bin_of(end) == bin)
            end++;

        Eigen::Vector3d gyr_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d acc_sum = Eigen::Vector3d::Zero();
        for (size_t i = begin; i < end; i++)
        {
            gyr_sum += std::get<1>(imu[i]).cast<double>();
            acc_sum += std::get<2>(imu[i]).cast<double>();
        }
        // stamped with the last sample: step 1 applies each reading over the interval that ends at its timestamp, so
        // the bin's mean time would put the orientation half a bin ahead (2.4 ms at 207 Hz)
        const double n = static_cast<double>(end - begin);
        averaged.emplace_back(std::get<0>(imu[end - 1]), (gyr_sum / n).cast<float>(), (acc_sum / n).cast<float>());
        begin = end;
    }
    return averaged;
}

void rotate_imu(
    std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>>& imu, const Eigen::Quaterniond& imu_to_lidar)
{
    const Eigen::Matrix3d rotation = imu_to_lidar.normalized().toRotationMatrix();
    for (auto& [timestamps, gyr, acc] : imu)
    {
        gyr = (rotation * gyr.cast<double>()).cast<float>();
        acc = (rotation * acc.cast<double>()).cast<float>();
    }
}

namespace
{
    // Byte offset of the uint16 LAS extra-bytes attribute `name` within a point's
    // extra bytes, or -1 when the file does not describe one by that name and type.
    int find_u16_extra_bytes_attribute(const laszip_header* header, const char* name)
    {
        // LAS 1.4 extra-bytes descriptor: 192 bytes each, data_type 1-based (3 = uint16,
        // 0 = undocumented with `options` holding the byte count).
        constexpr size_t kDescriptorSize = 192;
        constexpr int kTypeSize[] = { 0, 1, 1, 2, 2, 4, 4, 8, 8, 4, 8 };
        for (laszip_U32 i = 0; i < header->number_of_variable_length_records; ++i)
        {
            const laszip_vlr_struct& vlr = header->vlrs[i];
            if (vlr.record_id != 4 || std::strncmp(vlr.user_id, "LASF_Spec", 16) != 0 || vlr.data == nullptr)
                continue;
            int start = 0;
            for (size_t a = 0; a + kDescriptorSize <= vlr.record_length_after_header; a += kDescriptorSize)
            {
                const laszip_U8* d = vlr.data + a;
                const int data_type = d[2];
                char attribute[33] = {};
                std::memcpy(attribute, d + 4, 32);
                if (std::strcmp(attribute, name) == 0)
                    return data_type == 3 ? start : -1;
                start += data_type == 0 ? d[3] : (data_type <= 10 ? kTypeSize[data_type] : 0);
            }
        }
        return -1;
    }
} // namespace

std::vector<Point3Di> load_point_cloud(
    const std::string& lazFile,
    bool ommit_points_with_timestamp_equals_zero,
    double filter_threshold_xy_inner,
    double filter_threshold_xy_outer,
    const std::unordered_map<int, Eigen::Affine3d>& calibrations,
    std::vector<uint16_t>* rings,
    size_t keep_every,
    bool throw_on_read_error)
{
    std::vector<Point3Di> points;
    laszip_POINTER laszip_reader;
    if (laszip_create(&laszip_reader))
    {
        spdlog::error("DLL ERROR: creating laszip reader");
        std::abort();
    }

    laszip_BOOL is_compressed = 0;
    if (laszip_open_reader(laszip_reader, lazFile.c_str(), &is_compressed))
    {
        spdlog::error("DLL ERROR: opening laszip reader for '{}'\n", lazFile);
        std::abort();
    }

    laszip_header* header;

    if (laszip_get_header_pointer(laszip_reader, &header))
    {
        spdlog::error("DLL ERROR: getting header pointer from laszip reader");
        std::abort();
    }

    laszip_point* point;
    if (laszip_get_point_pointer(laszip_reader, &point))
    {
        spdlog::error("DLL ERROR: getting point pointer from laszip reader");
        std::abort();
    }

    int counter_ts0 = 0;
    int counter_filtered_points = 0;
    // LAS point formats carrying rgb: 2, 3, 5, 7, 8, 10
    const int fmt = header->point_data_format;
    const bool has_rgb = fmt == 2 || fmt == 3 || fmt == 5 || fmt == 7 || fmt == 8 || fmt == 10;

    if (rings)
        rings->clear();
    const int ring_offset = rings ? find_u16_extra_bytes_attribute(header, "ring") : -1;
    if (keep_every < 1)
        keep_every = 1;

    for (laszip_U32 j = 0; j < header->number_of_point_records; j++)
    {
        if (laszip_read_point(laszip_reader))
        {
            laszip_close_reader(laszip_reader);
            laszip_destroy(laszip_reader);
            if (throw_on_read_error)
                throw std::ios_base::failure(
                    "LASzip failed to read point " + std::to_string(j) + " in '" + lazFile + "'",
                    std::make_error_code(std::errc::io_error));
            spdlog::error("DLL ERROR: reading point {}", j);
            return points;
        }

        // the record still has to be read (LAZ decodes sequentially), but it is not converted or stored
        if (j % keep_every != 0)
        {
            counter_filtered_points++;
            continue;
        }

        Point3Di p;
        int id = point->user_data;

        if (!calibrations.empty())
        {
            if (!calibrations.contains(id))
            {
                std::cout << "Point with lidar id " << id << " does not have calibration, skipping point (maybe data is corrupted)"
                          << std::endl;
                continue;
            }
        }

        Eigen::Affine3d calibration = calibrations.empty() ? Eigen::Affine3d::Identity() : calibrations.at(id);
        const Eigen::Vector3d pf(
            header->x_offset + header->x_scale_factor * static_cast<double>(point->X),
            header->y_offset + header->y_scale_factor * static_cast<double>(point->Y),
            header->z_offset + header->z_scale_factor * static_cast<double>(point->Z));

        p.point = calibration * (pf);
        p.lidarid = id;
        p.timestamp = point->gps_time;
        p.intensity = point->intensity;
        if (has_rgb)
        {
            p.rgb[0] = static_cast<uint8_t>(point->rgb[0] >> 8);
            p.rgb[1] = static_cast<uint8_t>(point->rgb[1] >> 8);
            p.rgb[2] = static_cast<uint8_t>(point->rgb[2] >> 8);
        }

        if (p.timestamp == 0 && ommit_points_with_timestamp_equals_zero)
        {
            counter_ts0++;
        }
        else
        {
            if (sqrt(pf.x() * pf.x() + pf.y() * pf.y()) > filter_threshold_xy_inner &&
                sqrt(pf.x() * pf.x() + pf.y() * pf.y()) < filter_threshold_xy_outer)
            {
                points.emplace_back(p);
                if (rings)
                {
                    uint16_t ring = 0;
                    if (ring_offset >= 0 && ring_offset + 2 <= point->num_extra_bytes)
                        std::memcpy(&ring, point->extra_bytes + ring_offset, 2);
                    rings->push_back(ring);
                }
            }
            else
            {
                counter_filtered_points++;
            }
        }
    }

    std::cout << "header->number_of_point_records: " << header->number_of_point_records << std::endl;
    std::cout << "counter_filtered_points: " << counter_filtered_points << std::endl;

    std::cout << header->number_of_point_records << " - " << counter_filtered_points << " = " << points.size();
    if (counter_ts0 > 0)
    {
        std::cout << " (points with 0 timestamp: " << counter_ts0 << ")";
    }
    std::cout << std::endl;

    laszip_close_reader(laszip_reader);
    laszip_destroy(laszip_reader);
    return points;
}

std::vector<LidarGap> find_lidar_gaps(const std::vector<Point3Di>& points, double min_gap_s)
{
    std::vector<LidarGap> gaps;
    for (size_t i = 1; i < points.size(); i++)
    {
        const double length = points[i].timestamp - points[i - 1].timestamp;
        if (length > min_gap_s)
        {
            gaps.push_back({ points[i - 1].timestamp, length });
        }
    }
    return gaps;
}

StationaryMode parse_stationary_mode(const std::string& mode)
{
    if (mode == "merge")
        return StationaryMode::Merge;
    if (mode == "skip_map_update")
        return StationaryMode::SkipMapUpdate;
    return StationaryMode::Off;
}

std::vector<NodeRange> plan_nodes(
    const std::vector<double>& pose_times,
    size_t chunk_size,
    const std::vector<std::pair<double, double>>& rest_segments,
    double min_duration_s,
    bool merge)
{
    std::vector<NodeRange> nodes;
    if (chunk_size == 0)
        return nodes;
    const size_t n_chunks = pose_times.size() / chunk_size;
    if (n_chunks == 0)
        return nodes;

    // [first, last] chunk of each merged stretch, ascending
    struct Merge
    {
        size_t first;
        size_t last;
        int segment;
    };
    std::vector<Merge> merges;
    for (size_t s = 0; s < rest_segments.size(); s++)
    {
        const double t_start = std::max(rest_segments[s].first, pose_times.front());
        const double t_end = rest_segments[s].second;
        if (t_end - t_start < min_duration_s)
            continue;

        size_t first = 0;
        while (first < n_chunks && pose_times[first * chunk_size] < t_start)
            first++;
        size_t end = first; // one past the last chunk inside the stretch
        while (end < n_chunks && pose_times[(end + 1) * chunk_size - 1] <= t_end)
            end++;
        if (end < first + 2)
            continue;
        if (!merges.empty() && first <= merges.back().last)
            continue;
        merges.push_back({ first, end - 1, static_cast<int>(s) });
    }

    size_t next_merge = 0;
    for (size_t c = 0; c < n_chunks;)
    {
        if (next_merge < merges.size() && merges[next_merge].first == c)
        {
            const Merge& m = merges[next_merge++];
            if (merge)
                nodes.push_back({ m.first * chunk_size, (m.last + 1) * chunk_size, m.segment });
            else
                for (size_t k = m.first; k <= m.last; k++)
                    nodes.push_back({ k * chunk_size, (k + 1) * chunk_size, m.segment });
            c = m.last + 1;
        }
        else
        {
            nodes.push_back({ c * chunk_size, (c + 1) * chunk_size, -1 });
            c++;
        }
    }
    return nodes;
}

double node_points_end_time(const std::vector<double>& pose_times, const NodeRange& node, double max_gap_s)
{
    const double last = pose_times[node.end - 1];
    if (node.end < pose_times.size() && pose_times[node.end] - last <= max_gap_s)
        return pose_times[node.end];
    return last;
}

std::unordered_map<int, std::string> MLvxCalib::GetIdToSnMapping(const std::string& filename)
{
    if (!std::filesystem::exists(filename))
    {
        std::cout << "!std::filesystem::exists(filename) '" << filename << "'" << std::endl;
        return std::unordered_map<int, std::string>();
    }
    std::unordered_map<int, std::string> dataMap;
    std::ifstream fst(filename);
    std::string line;
    while (std::getline(fst, line))
    {
        std::istringstream iss(line);
        int key;
        std::string value;

        if (iss >> key >> value)
        {
            dataMap[key] = value;
        }
        else
        {
            std::cerr << "Failed to parse line: " << line << std::endl;
        }
    }
    return dataMap;
}

inline bool JsonGetBool(const nlohmann::json& obj, const char* key, bool defaultValue = false)
{
    if (!obj.contains(key))
        return defaultValue;

    const auto& v = obj.at(key);

    if (v.is_boolean())
        return v.get<bool>();

    if (v.is_string())
    {
        std::string s = v.get<std::string>();
        std::transform(s.begin(), s.end(), s.begin(), ::toupper);
        return (s == "TRUE" || s == "1" || s == "YES");
    }

    return defaultValue;
}

std::unordered_map<std::string, Eigen::Affine3d> MLvxCalib::GetCalibrationFromFile(const std::string& filename)
{
    std::unordered_map<std::string, Eigen::Affine3d> dataMap;
    std::ifstream file;
    using json = nlohmann::json;
    json jsonData;

    file.open(filename);
    if (!file)
    {
        std::cerr << "Cannot open file '" << filename << "'" << std::endl;
        return {};
    }

    try
    {
        jsonData = json::parse(file);
    } catch (const json::exception& e)
    {
        std::cerr << "JSON parsing error in file '" << filename << "': " << e.what() << std::endl;
        return {};
    }

    if (!jsonData.contains("calibration"))
        return {};

    // Iterate through the JSON object and parse each value into Eigen::Affine3d
    for (auto& calibrationEntry : jsonData["calibration"].items())
    {
        const std::string& lidarSn = calibrationEntry.key();
        Eigen::Matrix4d value;

        bool identity = JsonGetBool(calibrationEntry.value(), "identity", false);
        if (identity)
        {
            dataMap[lidarSn] = Eigen::Matrix4d::Identity();
            continue;
        }

        assert(calibrationEntry.value().contains("data"));
        const auto matrixRawData = calibrationEntry.value()["data"];
        assert(matrixRawData.size() == 16);
        // Populate the Eigen::Affine3d matrix from the JSON array
        for (int i = 0; i < 4; ++i)
        {
            for (int j = 0; j < 4; ++j)
            {
                value(i, j) = matrixRawData[i * 4 + j]; // default is row-major order
            }
        }

        if (calibrationEntry.value().contains("order"))
        {
            std::string order = calibrationEntry.value()["order"].get<std::string>();

            std::transform(order.begin(), order.end(), order.begin(), ::toupper);
            if (order == "COLUMN")
                value.transposeInPlace(); // NOTE: `value = value.transpose()` aliases and corrupts the matrix; must transpose in place.
        }

        bool inverted = JsonGetBool(calibrationEntry.value(), "inverted", false);
        if (inverted)
            value = value.inverse().eval(); // `value = value.inverse()` aliases: Eigen needs the eval() to use a temporary here.

        Eigen::IOFormat HeavyFmt(Eigen::FullPrecision, 0, ", ", ";\n", "[", "]", "[", "]");

        dataMap[lidarSn] = value;
    }

    // check for blacklisted
    if (jsonData.contains("blacklist"))
    {
        json blacklist = jsonData["blacklist"];
        for (const auto& item : blacklist)
        {
            std::string blacklistedSn = item.get<std::string>();
            // dataMap[blacklistedSn] = Eigen::Matrix4d::Zero();
            // avoid dealing with zero matrices later on
            dataMap.erase(blacklistedSn);
        }
    }
    return dataMap;
}

std::string MLvxCalib::GetImuSnToUse(const std::string& filename)
{
    std::ifstream file;
    using json = nlohmann::json;
    json jsonData;

    file.open(filename);
    if (!file)
    {
        std::cerr << "Cannot open file '" << filename << "'" << std::endl;
        return {};
    }

    try
    {
        jsonData = json::parse(file);
    } catch (const json::exception& e)
    {
        std::cerr << "JSON parsing error in file '" << filename << "': " << e.what() << std::endl;
        return {};
    }

    if (!jsonData.contains("imuToUse"))
        return {};
    if (!jsonData["imuToUse"].is_string())
        return {};

    return jsonData["imuToUse"].get<std::string>();
}

std::unordered_map<int, Eigen::Affine3d> MLvxCalib::CombineIntoCalibration(
    const std::unordered_map<int, std::string>& idToSn, const std::unordered_map<std::string, Eigen::Affine3d>& calibration)
{
    if (calibration.empty())
    {
        return std::unordered_map<int, Eigen::Affine3d>();
    }
    std::unordered_map<int, Eigen::Affine3d> dataMap;
    for (const auto& [id, sn] : idToSn)
    {
        const auto& affine = calibration.at(sn);
        dataMap[id] = affine;
    }
    return dataMap;
}

int MLvxCalib::GetImuIdToUse(const std::unordered_map<int, std::string>& idToSn, const std::string& snToUse)
{
    if (snToUse.empty() || idToSn.empty())
    {
        std::cout << "snToUse.empty() || idToSn.empty()" << std::endl;
        std::cout << "(int)snToUse.empty()" << (int)snToUse.empty() << std::endl;
        std::cout << "(int)idToSn.empty()" << (int)idToSn.empty() << std::endl;
        std::cout << __FILE__ << " " << __LINE__ << std::endl;
        return 0;
    }
    for (const auto& [id, sn] : idToSn)
    {
        if (snToUse == sn)
        {
            return id;
        }
    }
    return 0;
}

fs::path get_next_result_path(const std::string& working_directory)
{
    std::regex pattern(R"(lio_result_(\d+))");
    int max_number = -1;
    for (const auto& entry : fs::directory_iterator(working_directory))
    {
        if (entry.is_directory())
        {
            std::smatch match;
            std::string folder_name = entry.path().filename().string();

            if (std::regex_match(folder_name, match, pattern))
            {
                int folder_number = std::stoi(match[1].str());
                max_number = std::max(max_number, folder_number);
            }
        }
    }
    return (working_directory / fs::path("lio_result_" + std::to_string(max_number + 1)));
}

bool loadLaz(
    const std::string& filename,
    std::vector<Point3Di>& points_out,
    const std::vector<int>& index_poses_i,
    const std::vector<Eigen::Affine3d>& intermediate_trajectory,
    const Eigen::Affine3d& m_pose)
{
    if (!std::filesystem::exists(filename))
    {
        std::cerr << "File does not exist: " << filename << std::endl;
        return false;
    }

    laszip_POINTER laszip_reader;
    if (laszip_create(&laszip_reader))
    {
        std::cerr << "DLL ERROR: creating laszip reader\n";
        return false;
    }

    laszip_BOOL is_compressed = 0;
    if (laszip_open_reader(laszip_reader, filename.c_str(), &is_compressed))
    {
        std::cerr << "ERROR: cannot open LAZ file: " << filename << std::endl;
        return false;
    }

    laszip_header* header;
    if (laszip_get_header_pointer(laszip_reader, &header))
    {
        std::cerr << "DLL ERROR: getting header pointer from laszip reader\n";
        return false;
    }

    laszip_I64 num_points = (header->number_of_point_records ? header->number_of_point_records : header->extended_number_of_point_records);

    laszip_point* point;
    if (laszip_get_point_pointer(laszip_reader, &point))
    {
        std::cerr << "DLL ERROR: getting point pointer from laszip reader\n";
        return false;
    }

    for (laszip_I64 i = 0; i < num_points; i++)
    {
        if (laszip_read_point(laszip_reader))
        {
            std::cerr << "DLL ERROR: reading point " << i << "\n";
            return false;
        }
        double coordinates[3];
        if (laszip_get_coordinates(laszip_reader, coordinates))
        {
            std::cerr << "DLL ERROR: getting coordinates\n";
            return false;
        }
        double x = coordinates[0];
        double y = coordinates[1];
        double z = coordinates[2];
        Point3Di p;
        p.point = intermediate_trajectory[index_poses_i[i]].inverse() * m_pose * Eigen::Vector3d(x, y, z);
        p.timestamp = point->gps_time * 1e-9;
        p.intensity = point->intensity;
        p.index_pose = index_poses_i[i];
        points_out.push_back(p);
    }

    if (laszip_close_reader(laszip_reader))
    {
        std::cerr << "DLL ERROR: closing reader\n";
        return false;
    }

    if (laszip_destroy(laszip_reader))
    {
        std::cerr << "DLL ERROR: destroying reader\n";
        return false;
    }

    return true;
}

bool load_poses(const fs::path& poses_file, std::vector<Eigen::Affine3d>& out_poses)
{
    std::ifstream infile(poses_file);
    if (!infile.is_open())
        return false;

    int N = 0;
    infile >> N;
    out_poses.resize(N);

    std::string filename_dummy;
    for (int i = 0; i < N; ++i)
    {
        std::getline(infile >> std::ws, filename_dummy);
        Eigen::Matrix4d mat;
        for (int r = 0; r < 4; ++r)
        {
            infile >> mat(r, 0) >> mat(r, 1) >> mat(r, 2) >> mat(r, 3);
        }
        out_poses[i] = Eigen::Affine3d(mat);
    }
    return true;
}

bool load_trajectory_csv(
    const std::string& filename,
    const Eigen::Affine3d& m_pose,
    std::vector<std::pair<double, double>>& intermediate_trajectory_timestamps,
    std::vector<Eigen::Affine3d>& intermediate_trajectory,
    std::vector<Eigen::Vector3d>& imu_om_fi_ka)
{
    std::ifstream file(filename);
    if (!file.is_open())
    {
        std::cerr << "Failed to open trajectory file: " << filename << std::endl;
        return false;
    }

    std::string line;
    std::getline(file, line); // skip header
    while (std::getline(file, line))
    {
        std::istringstream ss(line);
        double ts1, ts2;
        double p00, p01, p02, p03;
        double p10, p11, p12, p13;
        double p20, p21, p22, p23;
        double imu_x, imu_y, imu_z;

        ss >> ts1 >> p00 >> p01 >> p02 >> p03 >> p10 >> p11 >> p12 >> p13 >> p20 >> p21 >> p22 >> p23 >> ts2 >> imu_x >> imu_y >> imu_z;

        Eigen::Matrix4d rel_mat;
        rel_mat << p00, p01, p02, p03, p10, p11, p12, p13, p20, p21, p22, p23, 0, 0, 0, 1;

        Eigen::Affine3d relative_pose(rel_mat);
        Eigen::Affine3d global_pose = m_pose * relative_pose;

        intermediate_trajectory_timestamps.emplace_back(ts1 * 1e-9, ts2 * 1e-9);
        intermediate_trajectory.push_back(global_pose);
        imu_om_fi_ka.emplace_back(imu_x, imu_y, imu_z);
    }

    return true;
}

bool load_point_sizes(const std::filesystem::path& path, std::vector<int>& vector)
{
    std::ifstream in_file(path);
    if (!in_file)
    {
        std::cerr << "Failed to open index poses file: " << path << std::endl;
        return false;
    }
    nlohmann::json j;
    try
    {
        in_file >> j;
        if (!j.is_array())
        {
            std::cerr << "Invalid format: top-level JSON element is not an array in " << path << std::endl;
            return false;
        }
        vector.clear();
        for (const auto& val : j)
        {
            if (!val.is_number_integer())
            {
                std::cerr << "Invalid value: index_pose is not an integer.\n";
                return false;
            }
            vector.push_back(val.get<int>());
        }
    } catch (const std::exception& e)
    {
        std::cerr << "Error parsing index poses JSON: " << e.what() << std::endl;
        return false;
    }
    return true;
}

bool load_index_poses(const std::filesystem::path& path, std::vector<std::vector<int>>& index_poses_out)
{
    std::ifstream in_file(path);
    if (!in_file)
    {
        std::cerr << "Failed to open index poses file: " << path << std::endl;
        return false;
    }
    nlohmann::json j;
    try
    {
        in_file >> j;
        if (!j.is_array())
        {
            std::cerr << "Invalid format: top-level JSON element is not an array in " << path << std::endl;
            return false;
        }
        index_poses_out.clear();
        int tmp = 0;
        for (const auto& chunk : j)
        {
            if (!chunk.is_array())
            {
                std::cerr << "Invalid format: one of the chunks is not an array.\n";
                return false;
            }
            std::vector<int> chunk_indices;
            for (const auto& val : chunk)
            {
                if (!val.is_number_integer())
                {
                    std::cerr << "Invalid value: index_pose is not an integer.\n";
                    return false;
                }
                chunk_indices.push_back(val.get<int>());
            }
            index_poses_out.push_back(std::move(chunk_indices));
        }
    } catch (const std::exception& e)
    {
        std::cerr << "Error parsing index poses JSON: " << e.what() << std::endl;
        return false;
    }
    return true;
}

bool load_worker_data_from_results(const fs::path& session_file, std::vector<WorkerData>& worker_data_out)
{
#if 0
    std::ifstream f(session_file);
    if (!f.is_open()) {
        std::cerr << "Cannot open session file: " << session_file << std::endl;
        return false;
    }
    nlohmann::json jj;
    f >> jj;
    f.close();
    if (!jj.contains("Session Settings") || !jj.contains("laz_file_names")) {
        std::cerr << "Missing required session data!" << std::endl;
        return false;
    }
    auto j = jj["Session Settings"];
    auto laz_file_names = jj["laz_file_names"];  
    auto threshold_nr_poses = j["threshold_nr_poses"].get<int>();
    auto poses_path = j["poses_file_name"].get<std::string>();
    auto index_poses_path = j["index_poses_path"].get<std::string>();
    auto point_sizes_path = j["point_sizes_path"].get<std::string>();
    auto decimation = j["decimation"].get<double>();
    
    std::vector<Eigen::Affine3d> m_poses;
    if (!load_poses(poses_path, m_poses))
    {
        std::cerr << "Failed to load poses from " << poses_path << std::endl;
        return false;
    }

    std::vector<std::vector<int>> index_poses;
    if (!load_index_poses(index_poses_path, index_poses))
    {
        std::cerr << "Failed to load poses from " << poses_path << std::endl;
        return false;
    }
    std::vector<int> point_sizes;
    if (!load_point_sizes(point_sizes_path, point_sizes))
    {
        std::cerr << "Failed to load point sizes from " << poses_path << std::endl;
        return false;
    }
    std::vector<WorkerData> concatenated_worker_data;
    int i = 0;
    for (const auto& entry : laz_file_names)
    {
        if (!entry.contains("file_name"))
        {
            std::cerr << "Malformed entry in laz_file_names.\n";
            return false;
        }
        
        fs::path laz_path = entry["file_name"];
        fs::path base_dir = laz_path.parent_path();
        std::string base_name = laz_path.stem().string();
        std::string index_str = base_name.substr(base_name.find_last_of('_') + 1);
        std::string traj_name = "trajectory_lio_" + index_str + ".csv";
        fs::path traj_path = base_dir / traj_name;

        WorkerData wd;
        if (!load_trajectory_csv(traj_path.string(), m_poses[i],
                                 wd.intermediate_trajectory_timestamps,
                                 wd.intermediate_trajectory,
                                 wd.imu_om_fi_ka))
        {
            std::cerr << "Failed to load trajectory from " << traj_path << std::endl;
            return false;
        }
        if (!loadLaz(laz_path.string(), wd.original_points, index_poses[i], wd.intermediate_trajectory, m_poses[i]))
        {
            std::cerr << "Failed to load laz from " << laz_path << std::endl;
            return false;
        }
        concatenated_worker_data.push_back(wd);
        i++;
    }
    size_t concat_idx = 0;
    for (auto wd : concatenated_worker_data)  
    {
        size_t offset = 0;
        size_t points_offset = 0;
        int count = wd.intermediate_trajectory.size(); 
        int points_count = wd.original_points.size(); 
        while (count > 0)
        {
            int to_copy = std::min(threshold_nr_poses, count);
            WorkerData chunk_wd;
            chunk_wd.intermediate_trajectory.assign(wd.intermediate_trajectory.begin() + offset,
                                                    wd.intermediate_trajectory.begin() + offset + to_copy);
            chunk_wd.intermediate_trajectory_timestamps.assign(wd.intermediate_trajectory_timestamps.begin() + offset,
                                                               wd.intermediate_trajectory_timestamps.begin() + offset + to_copy);
            chunk_wd.imu_om_fi_ka.assign(wd.imu_om_fi_ka.begin() + offset,
                                         wd.imu_om_fi_ka.begin() + offset + to_copy);
            int to_copy_points = std::min(point_sizes[concat_idx++], points_count);
            chunk_wd.original_points.assign(wd.original_points.begin() + points_offset,
                                            wd.original_points.begin() + points_offset + to_copy_points);
            for (auto& p: chunk_wd.original_points)
            {
                p.index_pose -= offset;
            }
            offset += to_copy;
            count -= to_copy;
            points_offset += to_copy_points;
            points_count -= to_copy_points;
            chunk_wd.intermediate_points = decimate(chunk_wd.original_points, decimation, decimation, decimation);
            worker_data_out.push_back(chunk_wd);
        }
    }
    for (auto wd: worker_data_out)
    {
        int max_index_pose = 0;
        for (auto p : wd.original_points)
        {
            max_index_pose =  max_index_pose >  p.index_pose ? max_index_pose : p.index_pose;
        }
    }
    return true;
#endif
    return false;
}
