#include "trajectory_metadata.h"

#include <iomanip>
#include <sstream>

std::string trajectory_metadata_file_name(int scan)
{
    return "trajectory_metadata_" + std::to_string(scan) + ".csv";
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
