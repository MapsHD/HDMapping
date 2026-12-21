cmake_minimum_required(VERSION 4.0.0)

project(hd-mapping VERSION 0.109.0)

# Common settings
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


# Set up common paths
get_filename_component(REPOSITORY_DIRECTORY ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)
set(THIRDPARTY_DIRECTORY ${REPOSITORY_DIRECTORY}/3rdparty)
set(THIRDPARTY_DIRECTORY_BINARY ${REPOSITORY_DIRECTORY}/3rdpartyBinary)
set(EXTERNAL_LIBRARIES_DIRECTORY ${REPOSITORY_DIRECTORY}/external)

# Set up CPU optimization config
set(HD_CPU_OPTIMIZATION "AUTO" CACHE STRING "CPU optimization target (AUTO, INTEL, AMD, ARM, GENERIC)")
set_property(CACHE HD_CPU_OPTIMIZATION PROPERTY STRINGS AUTO INTEL AMD ARM GENERIC)

# Options to enable / disable specific components
option(BUILD_WITH_CLI_TOOLS "Build with command line tools" OFF)
option(BUILD_WITH_HD_MAPPER_APPLICATION "Build with hd_mapper tool" OFF)
option(BUILD_WITH_UTILITY_APPLICATION "Enable build of utility applications" OFF)

# Three-way profiler backend: NONE (zero overhead) | UTL (lightweight) | TRACY (full profiler)
set(HDMAPPING_PROFILER "NONE" CACHE STRING "Profiler backend: NONE | UTL | TRACY")
set_property(CACHE HDMAPPING_PROFILER PROPERTY STRINGS NONE UTL TRACY)
option(BUILD_WITH_BUNDLED_FREEGLUT "Build with bundled FreeGlut" ON)
option(BUILD_WITH_BUNDLED_GLEW "Build with bundled GLEW" ON)
option(BUILD_WITH_BUNDLED_LIBLASZIP "Build with bundled Lib LASZIP" ON)
option(BUILD_WITH_BUNDLED_ONETBB "Build with bundled oneTBB" ON)
option(BUILD_WITH_PYBIND "Enable pybind11 bindings" OFF)
# Declared before add_subdirectory(core): core builds core_no_gui, which the tests link, only when this is ON.
option(BUILD_TESTING "Build HDMapping unit tests" OFF)
option(HDMAPPING_ASSERT_ALWAYS_ABORT "Make HDMAPPING_ASSERT() abort on failure even in release (NDEBUG) builds" OFF)

add_definitions(-D_USE_MATH_DEFINES)

if (MSVC)
    add_definitions(-DNOMINMAX)
    add_definitions(-DWIN32_LEAN_AND_MEAN)
    add_compile_definitions(_ENABLE_EXTENDED_ALIGNED_STORAGE)
    # HDMAPPING_ASSERT's __VA_OPT__ needs the conforming preprocessor;
    add_compile_options(/Zc:preprocessor)
endif()

if(APPLE AND CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang")
    add_compile_definitions(USE_EXECUTION_PAR_UNSEQ=0)
else()
    add_compile_definitions(USE_EXECUTION_PAR_UNSEQ=1)
endif()

if(HDMAPPING_ASSERT_ALWAYS_ABORT)
    add_compile_definitions(HDMAPPING_ASSERT_ALWAYS_ABORT)
endif()

# Expand module seatch path
list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake/")

# TODO(mwlasiuk) : move
include_directories(shared/include)

# Packages setup and finding
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)

set(OpenGL_GL_PREFERENCE GLVND)
find_package(OpenGL REQUIRED)

# Output DLLs and EXEs to  common library and LIBs to another
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

# Bundled dylibs (e.g. freeglut) use an @rpath install name, and install(TARGETS)
# strips the build-tree RPATH, so installed executables need an explicit one
# pointing at <prefix>/lib or dyld fails with "no LC_RPATH's found".
if(APPLE)
    set(CMAKE_INSTALL_RPATH "@executable_path/../lib")
endif()

# TODO(mwlasiuk) : fix
# if(WIN32)
#     set(CMAKE_PDB_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
#     set(CMAKE_COMPILE_PDB_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
# endif()

# Configure shared header
include(${REPOSITORY_DIRECTORY}/cmake/configure.cmake)

# Include cmake configs
include(cmake/cpu_optimizations.cmake)
include(cmake/disable_target_warnings.cmake)
include(cmake/install_app.cmake)
include(cmake/platform.cmake)
include(cmake/imgui.cmake)
include(cmake/imguizmo.cmake)
include(cmake/implot.cmake)

# ============================================================================
# Configure all dependencies (3rdparty and external libraries)
# ============================================================================
include(cmake/dependencies.cmake)

# raylib/imgui_raylib/rlimgui/imguizmo_raylib targets, needed before
# add_subdirectory(core) below since core's own CMakeLists.txt defines a
# core_raylib target (holding shared raylib rendering/camera/picking code,
# e.g. core/include/Core/raylib_render.hpp) that links against them. Required
# unconditionally: apps/multi_view_tls_registration (step2) is raylib-based.
include(cmake/raylib.cmake)
include(cmake/step1_run_report.cmake)

# ============================================================================
# Core Library
# ============================================================================
add_subdirectory(core)
add_subdirectory(calib_core)
add_subdirectory(raylib_widgets)

# ============================================================================
# Unit tests (opt-in: cmake -DBUILD_TESTING=ON, option declared at the top)
# ============================================================================
if(BUILD_TESTING)
    enable_testing()
    add_subdirectory(shared/tests)
    add_subdirectory(core/tests)
    add_subdirectory(calib_core/tests)
    add_subdirectory(apps/lidar_odometry_step_1/tests)
    add_subdirectory(apps/multi_session_registration/tests)
    add_subdirectory(rosbags/tests)
endif()

set(CORE_LIBRARIES core)
set(GUI_LIBRARIES imgui imguizmo implot)

if(BUILD_WITH_CLI_TOOLS)
    add_subdirectory(apps/console_tools)
endif()

if(BUILD_WITH_HD_MAPPER_APPLICATION)
    add_subdirectory(apps/hd_mapper)
endif()

# Applications for typical workflow - see images/workflow.png
add_subdirectory(apps/mandeye_raw_data_viewer)
add_subdirectory(apps/lidar_odometry_step_1)
add_subdirectory(apps/mandeye_single_session_viewer)
add_subdirectory(apps/multi_view_tls_registration)
add_subdirectory(apps/multi_session_registration)
add_subdirectory(apps/session_uncertainty_calculation)
add_subdirectory(apps/session_to_session_rigid_registration)
add_subdirectory(apps/camera_lidar_trajectory_viewer)
add_subdirectory(apps/mandeye_mission_recorder_calibration)

if(BUILD_WITH_UTILITY_APPLICATION)
    add_subdirectory(apps/split_multi_livox)
    add_subdirectory(apps/precision_forestry_tools)
    add_subdirectory(apps/compare_trajectories)
    add_subdirectory(apps/livox_mid_360_intrinsic_calibration)
    add_subdirectory(apps/concatenate_multi_livox)
    add_subdirectory(apps/camera_lidar_calibration)
    add_subdirectory(apps/camera_lidar_intrinsics_calib)
    add_subdirectory(apps/downsample)
endif()

# NOTE(mwlasiuk) : disable warnings for third party libraries so they do not pollute build logs

###
### DISABLE WARNINGS FOR THIRDPARTY CODE - START
###

if(NOT WIN32)
    disable_target_warnings(laszip)
    disable_target_warnings(laszip_api)
else()
    disable_target_warnings(laszip3)
    disable_target_warnings(laszip_api3)
endif()

if(NOT WIN32)
    disable_target_warnings(tbb)
    disable_target_warnings(tbbbind_2_5)
else()
    disable_target_warnings(tbb)
endif()

disable_target_warnings(freeglut)
disable_target_warnings(freeglut_static)
disable_target_warnings(libglew_static)
disable_target_warnings(libglew_shared)
disable_target_warnings(spdlog)
disable_target_warnings(vqf)
disable_target_warnings(Fusion)

###
### DISABLE WARNINGS FOR THIRDPARTY CODE - END
###

# CPack configuration
set(CPACK_PACKAGE_NAME "hd_mapping")
set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
# Package only the applications, not the headers, static libs and CMake configs
# that bundled third-party subprojects (eigen, glew, raylib, ...) install.
set(CPACK_INSTALL_CMAKE_PROJECTS "${CMAKE_BINARY_DIR};${PROJECT_NAME};${HDMAPPING_INSTALL_COMPONENT};/")

set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "HD Mapping debian package for Mandeye")
set(CPACK_PACKAGE_CONTACT "januszbedkowski@gmail.com")
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "Janusz Bedkowski <januszbedkowski@gmail.com>")
# Derive runtime dependencies (libglut, liblaszip, libtbb, libopencv-*, ...)
# from the packaged binaries instead of listing them by hand.
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)
if(WIN32)
    set(CPACK_GENERATOR "ZIP")
else()
    set(CPACK_GENERATOR "DEB")
endif()

set(CPACK_DEBIAN_PACKAGE_SECTION "utils")
set(CPACK_DEBIAN_PACKAGE_PRIORITY "optional")
set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE "amd64")

include(CPack)
