cmake_minimum_required(VERSION 4.0.0)

project(lidar_odometry_step_1_tests)

include(${REPOSITORY_DIRECTORY}/recording_sources/recording_sources.cmake)

# Unit tests for lidar_odometry_utils.h/.cpp: the MLvxCalib namespace, which
# parses Livox extrinsic/IMU calibration files (.json/.mjc and .sn),
# find_lidar_gaps(), average_imu_to_rate() and rotate_imu(). Compiles
# the real lidar_odometry_utils.cpp (no GUI code path, WITH_GUI left
# undefined) instead of the whole lidar_odometry_step_1 app, so the include
# dirs/link libraries below are the subset that TU actually needs: laszip and
# TBB for load_point_cloud() and decimate(), core_no_gui for
# Core/ndt.h & Core/hash_utils.h symbols, and vqf/Fusion/unordered_dense/
# spdlog/UTL for the rest of lidar_odometry_utils.h's includes. Uses doctest,
# same as shared/tests.
add_executable(lidar_odometry_step_1_tests
    test_mlvx_calib.cpp
    test_lidar_gaps.cpp
    test_laz_csv_source.cpp
    test_plan_nodes.cpp
    test_imu_load.cpp
    test_normal_histogram.cpp
    test_lidar_hessian.cpp
    ../lidar_hessian.cpp
    test_trajectory_metadata.cpp
    ../trajectory_metadata.cpp
    ${RECORDING_SOURCE_CORE_FILES}
    ../lidar_odometry_utils.cpp
    ../output_folders.cpp
    test_output_folders.cpp
)

target_include_directories(lidar_odometry_step_1_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${REPOSITORY_DIRECTORY}/recording_sources
    ${THIRDPARTY_DIRECTORY}/doctest
    ${REPOSITORY_DIRECTORY}/core/include
    ${THIRDPARTY_DIRECTORY}
    ${EIGEN3_INCLUDE_DIR}
    ${THIRDPARTY_DIRECTORY}/json/include
    ${LASZIP_INCLUDE_DIR}/LASzip/include
    ${THIRDPARTY_DIRECTORY}/observation_equations/codes
    ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp
    ${THIRDPARTY_DIRECTORY}/Fusion/Fusion
)

target_link_libraries(lidar_odometry_step_1_tests PRIVATE
    core_no_gui
    vqf
    Fusion
    unordered_dense::unordered_dense
    spdlog::spdlog
    UTL::include
    ${PLATFORM_LASZIP_LIB}
    ${PLATFORM_MISCELLANEOUS_LIBS}
)

if (MSVC)
    target_compile_definitions(lidar_odometry_step_1_tests PRIVATE _USE_MATH_DEFINES)
    target_compile_options(lidar_odometry_step_1_tests PRIVATE /bigobj)
endif()

include(CTest)
add_test(NAME lidar_odometry_step_1_tests COMMAND lidar_odometry_step_1_tests)
