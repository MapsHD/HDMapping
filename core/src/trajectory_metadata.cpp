#include <pch/pch.h>

#include <Core/trajectory_metadata.h>

#include <fstream>
#include <iomanip>
#include <sstream>

namespace
{
    //! Reads the columns that trajectory_metadata_values() writes; the eigenvalues follow from the matrices and are left out.
    bool read_values(std::istream& row, LidarHessian& node)
    {
        int optimized = 0;
        row >> optimized >> node.num_normals;
        node.at_rest = optimized == 0;
        for (int r = 0; r < 6; ++r)
            for (int c = r; c < 6; ++c)
            {
                row >> node.hessian(r, c);
                node.hessian(c, r) = node.hessian(r, c);
            }
        for (int r = 0; r < 3; ++r)
            for (int c = r; c < 3; ++c)
            {
                row >> node.normals(r, c);
                node.normals(c, r) = node.normals(r, c);
            }
        return static_cast<bool>(row) && node.hessian.allFinite() && node.normals.allFinite();
    }
} // namespace

std::string trajectory_metadata_file_name(const std::string& scan)
{
    return "trajectory_metadata_" + scan + ".csv";
}

std::string trajectory_metadata_header()
{
    static const char* const names[] = { "x", "y", "z", "rx", "ry", "rz" };
    std::ostringstream out;
    out << "timestamp_nanoseconds node optimized num_normals";
    for (int row = 0; row < 6; ++row)
        for (int col = row; col < 6; ++col)
            out << " hessian_" << names[row] << "_" << names[col];
    for (int row = 0; row < 3; ++row)
        for (int col = row; col < 3; ++col)
            out << " normals_" << names[row] << "_" << names[col];
    for (const char* table : { "translation", "rotation", "normals" })
        for (int axis = 0; axis < 3; ++axis)
            out << " eigenvalue_" << table << "_" << names[axis];
    return out.str();
}

std::string trajectory_metadata_values(const LidarHessian* lidar_hessian)
{
    static const LidarHessian none;
    const bool valid = lidar_hessian && lidar_hessian->hessian.allFinite() && lidar_hessian->normals.allFinite();
    const LidarHessian& node = valid ? *lidar_hessian : none;

    std::ostringstream out;
    out << std::setprecision(9) << (valid ? 1 : 0) << " " << node.num_normals;
    for (int row = 0; row < 6; ++row)
        for (int col = row; col < 6; ++col)
            out << " " << node.hessian(row, col);
    for (int row = 0; row < 3; ++row)
        for (int col = row; col < 3; ++col)
            out << " " << node.normals(row, col);

    const Eigen::Matrix3d translation = node.hessian.topLeftCorner<3, 3>();
    const Eigen::Matrix3d rotation = node.hessian.bottomRightCorner<3, 3>();
    for (const Eigen::Matrix3d& table : { translation, rotation, node.normals })
    {
        const Eigen::Vector3d eigenvalues = directional_balance(table).eigenvalues;
        out << " " << eigenvalues.x() << " " << eigenvalues.y() << " " << eigenvalues.z();
    }
    return out.str();
}

bool load_trajectory_metadata(
    const std::filesystem::path& file, const std::vector<double>& timestamps, TrajectoryMetadata& metadata, std::string& error)
{
    std::ifstream in(file);
    std::string line;
    if (!std::getline(in, line))
    {
        error = "cannot be read";
        return false;
    }
    if (!line.starts_with(trajectory_metadata_header())) // columns added later go at the end
    {
        error = "has other columns";
        return false;
    }

    TrajectoryMetadata result;
    result.node_of_pose.reserve(timestamps.size());
    while (std::getline(in, line))
    {
        if (line.find_first_not_of(" \r") == std::string::npos)
            continue;
        const size_t pose = result.node_of_pose.size();
        std::istringstream row(line);
        double timestamp = 0.0;
        size_t node = 0;
        if (!(row >> timestamp >> node))
        {
            error = "has an unreadable row for pose " + std::to_string(pose);
            return false;
        }
        if (pose >= timestamps.size() || timestamp != timestamps[pose])
        {
            error = "does not match the trajectory at pose " + std::to_string(pose);
            return false;
        }
        // the rows of a node are consecutive and repeat its values
        if (result.nodes.empty() || result.nodes.back().node != node)
        {
            LidarHessian values;
            values.node = node;
            if (!read_values(row, values))
            {
                error = "has unreadable values for pose " + std::to_string(pose);
                return false;
            }
            result.nodes.push_back(values);
        }
        result.node_of_pose.push_back(result.nodes.size() - 1);
    }
    if (result.node_of_pose.size() != timestamps.size())
    {
        error = "has " + std::to_string(result.node_of_pose.size()) + " rows for " + std::to_string(timestamps.size()) + " poses";
        return false;
    }
    metadata = std::move(result);
    return true;
}
