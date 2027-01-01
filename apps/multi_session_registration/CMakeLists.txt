cmake_minimum_required(VERSION 4.0.0)

project(multi_session_registration_step_3)

# Source files
set(SOURCES
    multi_session_registration.cpp
    multi_session_factor_graph.cpp
    control_points_window.cpp
    edge_explorer_window.cpp
    project_control_points.cpp
    qgis_export.cpp
    gizmo_pivot.cpp
    ground_truth_spacing_detector.cpp
    lidar_constraints_window.cpp
    project_file.cpp
    raylib_utils.cpp
    session_store.cpp
    trajectory_revisit_detector.cpp
    undo_stack.cpp
)

# Windows: add resource file
if(WIN32)
    list(APPEND SOURCES "resource.rc")
endif()

add_executable(
  multi_session_registration_step_3 ${SOURCES}
  )

target_compile_definitions(multi_session_registration_step_3 PRIVATE -DWITH_GUI=1)

target_include_directories(
  multi_session_registration_step_3
  PRIVATE include
          ${REPOSITORY_DIRECTORY}/core/include
          ${REPOSITORY_DIRECTORY}/core_hd_mapping/include
          ${THIRDPARTY_DIRECTORY}
          ${THIRDPARTY_DIRECTORY}/glm
          ${EIGEN3_INCLUDE_DIR}
          ${THIRDPARTY_DIRECTORY}/imgui
          ${THIRDPARTY_DIRECTORY}/imgui/backends
          ${THIRDPARTY_DIRECTORY}/ImGuizmo
          ${THIRDPARTY_DIRECTORY}/json/include
          ${THIRDPARTY_DIRECTORY}/portable-file-dialogs-master
          ${THIRDPARTY_DIRECTORY}/glew-cmake/include
          ${THIRDPARTY_DIRECTORY}/observation_equations/codes
          ${THIRDPARTY_DIRECTORY}/freeglut/include
          ${LASZIP_INCLUDE_DIR}/LASzip/include)

target_link_libraries(
  multi_session_registration_step_3
  # PRIVATE ${THIRDPARTY_DIRECTORY}/glew-2.2.0/lib/Release/x64/glew32s.lib
  # raylib-based like step 2; core_raylib brings in core, raylib and ScanRenderer, core_raylib_utils the
  # shared raylib replacement for <Core/utils.hpp>.
  core_raylib_utils
  core_raylib_gui
  core_raylib
  raylib_widgets
  imgui_raylib
  rlimgui
  imguizmo_raylib
  ${PLATFORM_LASZIP_LIB}
  ${PLATFORM_MISCELLANEOUS_LIBS}
  spdlog::spdlog)

hdmapping_copy_runtime_dlls(multi_session_registration_step_3)

if (MSVC)
    target_compile_options(multi_session_registration_step_3 PRIVATE /bigobj)
endif()

hdmapping_install_app(multi_session_registration_step_3)