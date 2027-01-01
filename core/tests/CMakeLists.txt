cmake_minimum_required(VERSION 4.0.0)

project(hdmapping_core_tests)

# Unit tests for core/ (core_no_gui, the GUI-less build of the core library).
# Uses doctest, same as shared/tests.
add_executable(hdmapping_core_tests
    test_control_point_importer.cpp
    test_hash_utils.cpp
    test_imu_rest_detection.cpp
    test_pair_wise_icp.cpp
    test_instrument_offset.cpp
    test_intermediate_points_cache.cpp
    test_georeferenced_export.cpp
    test_gnss_filter.cpp
    test_gnss_topocentric.cpp
    test_kml_placemarks.cpp
    test_lidar_hessian.cpp
    test_point_cloud_decimate.cpp
    test_point_cloud_las_colors.cpp
    test_resso_scan_names.cpp
    test_save_poses.cpp
    test_session_control_points.cpp
    test_trajectory_metadata.cpp
)

target_include_directories(hdmapping_core_tests PRIVATE
    ${THIRDPARTY_DIRECTORY}/doctest
    ${REPOSITORY_DIRECTORY}/core/include
    ${EIGEN3_INCLUDE_DIR}
    ${LASZIP_INCLUDE_DIR}/LASzip/include
    ${THIRDPARTY_DIRECTORY}/json/include
)

target_link_libraries(hdmapping_core_tests PRIVATE
    core_no_gui
    ${PLATFORM_LASZIP_LIB}
    ${PLATFORM_MISCELLANEOUS_LIBS}
)

if (MSVC)
    target_compile_definitions(hdmapping_core_tests PRIVATE _USE_MATH_DEFINES)
endif()

include(CTest)
add_test(NAME hdmapping_core_tests COMMAND hdmapping_core_tests)
if(WIN32 AND PROJ_DB)
    # The prebuilt PROJ finds proj.db only where deploy_mandeye.bat copies it; the CRS export tests need it.
    cmake_path(GET PROJ_DB PARENT_PATH proj_data_dir)
    set_tests_properties(hdmapping_core_tests PROPERTIES ENVIRONMENT "PROJ_DATA=${proj_data_dir}")
endif()
