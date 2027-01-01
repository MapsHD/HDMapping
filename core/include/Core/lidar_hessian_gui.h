#pragma once

#include <Core/lidar_hessian.h>

#include "raylib.h"

#include <Eigen/Dense>

//! One of the three 3x3 tables of a LidarHessian, as shown to the user.
struct LidarHessianTable
{
    const char* name;
    const char* hint;
    Color color; //!< of its ellipsoids and plots
};

inline constexpr int num_lidar_hessian_tables = 3;
inline constexpr LidarHessianTable lidar_hessian_tables[num_lidar_hessian_tables] = {
    { "Translation", "How well the LiDAR points hold the position", { 255, 153, 26, 255 } },
    { "Rotation", "How well the LiDAR points hold the orientation", { 230, 77, 230, 255 } },
    { "Normals", "How many matched surfaces face each direction; describes the scene, not the optimizer", { 51, 204, 255, 255 } },
};

//! The matrix of lidar_hessian_tables[table].
Eigen::Matrix3d lidar_hessian_table(const LidarHessian& lidar_hessian, int table);

//! ImGui widgets with everything about one node: bars, interpretation, Hessian and normals. Goes into the current window.
//! @param lidar_hessian in map axes, as the texts say
void lidar_hessian_details(const LidarHessian& lidar_hessian);
