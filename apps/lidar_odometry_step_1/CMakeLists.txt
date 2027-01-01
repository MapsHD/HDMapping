cmake_minimum_required(VERSION 4.0.0)

project(lidar_odometry_step_1)

# Apply the chosen profiler backend to a target.
function(target_apply_hdmapping_profiler TARGET)
    if(HDMAPPING_PROFILER STREQUAL "TRACY")
        target_compile_definitions(${TARGET} PRIVATE
            HDMAPPING_PROFILER_TRACY TRACY_ENABLE TRACY_ON_DEMAND
            UTL_PROFILER_DISABLE)   # silence any remaining UTL_PROFILER_* calls
        target_link_libraries(${TARGET} PRIVATE TracyClient)
    elseif(HDMAPPING_PROFILER STREQUAL "UTL")
        target_compile_definitions(${TARGET} PRIVATE HDMAPPING_PROFILER_UTL)
    else()
        target_compile_definitions(${TARGET} PRIVATE UTL_PROFILER_DISABLE)
    endif()
endfunction()

include(${REPOSITORY_DIRECTORY}/recording_sources/recording_sources.cmake)

# Source files
set(SOURCES
  lidar_odometry_utils.h lidar_odometry_utils.cpp
  lidar_odometry_utils_optimizers.cpp
  lidar_odometry.cpp lidar_odometry.h
  cell_exit_tracker.h
  lidar_hessian.h lidar_hessian.cpp
  trajectory_metadata.h trajectory_metadata.cpp
  point_to_point_sums.h
  pose_chain_solver.h pose_chain_solver.cpp
  points_global_spill.h points_global_spill.cpp
  output_folders.h output_folders.cpp
  ${RECORDING_SOURCE_CORE_FILES}
  raw_cloud_loader.h raw_cloud_loader.cpp
  toml_io.h toml_io.cpp
)

# Windows: add resource file
if(WIN32)
    list(APPEND SOURCES "resource.rc")
endif()


add_executable(
  lidar_odometry_step_1 lidar_odometry_gui.cpp christmas_snow.h christmas_snow.cpp ${SOURCES} ${RECORDING_SOURCE_FILES}
  )

target_compile_definitions(lidar_odometry_step_1 PRIVATE WITH_GUI=1)
target_apply_hdmapping_profiler(lidar_odometry_step_1)

target_include_directories(
  lidar_odometry_step_1
  PRIVATE include
          ${CMAKE_CURRENT_SOURCE_DIR}
          ${REPOSITORY_DIRECTORY}/recording_sources
          ${REPOSITORY_DIRECTORY}/core/include
          ${REPOSITORY_DIRECTORY}/core_hd_mapping/include
          ${THIRDPARTY_DIRECTORY}
          ${THIRDPARTY_DIRECTORY}/glm
          ${EIGEN3_INCLUDE_DIR}
          ${THIRDPARTY_DIRECTORY}/tomlplusplus/include
          ${THIRDPARTY_DIRECTORY}/json/include
          ${THIRDPARTY_DIRECTORY}/portable-file-dialogs-master
          ${LASZIP_INCLUDE_DIR}/LASzip/include
          ${THIRDPARTY_DIRECTORY}/observation_equations/codes
          ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp
          ${THIRDPARTY_DIRECTORY}/Fusion/Fusion
          ${REPOSITORY_DIRECTORY}/rosbags)

target_link_libraries(
          lidar_odometry_step_1
          PRIVATE
          ${RECORDING_SOURCE_LIBRARIES}
          step1_run_report
          # core_raylib_utils brings in core_raylib (core, raylib), raylib_widgets and rlImGui.
          core_raylib_utils
          imgui_raylib
          imguizmo_raylib
          vqf
          Fusion
          unordered_dense::unordered_dense
          spdlog::spdlog
          UTL::include
          ${PLATFORM_LASZIP_LIB}
          ${PLATFORM_MISCELLANEOUS_LIBS})

hdmapping_copy_runtime_dlls(lidar_odometry_step_1)

if (MSVC)
    target_compile_options(lidar_odometry_step_1 PRIVATE /bigobj)
endif()

hdmapping_install_app(lidar_odometry_step_1)
