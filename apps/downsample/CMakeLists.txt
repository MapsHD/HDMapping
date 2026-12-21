cmake_minimum_required(VERSION 4.0.0)

project(downsample)

set(DOWNSAMPLE_VERSION "${CMAKE_PROJECT_VERSION}")
string(REPLACE "." "," DOWNSAMPLE_VERSION_RESOURCE "${DOWNSAMPLE_VERSION}.0")
configure_file(downsample_version.h.in downsample_version.h @ONLY)

set(SOURCES
    downsample.cpp
    downsample_console.cpp
    downsample_core.cpp
    ../lidar_odometry_step_1/lidar_odometry_utils.cpp
    "../../core/src/utils.cpp"
)

if(WIN32)
    list(APPEND SOURCES resource.rc)
endif()

add_executable(downsample ${SOURCES})

target_include_directories(
  downsample
  PRIVATE include
  ${CMAKE_CURRENT_BINARY_DIR}
  ${REPOSITORY_DIRECTORY}/core/include
  ${REPOSITORY_DIRECTORY}/core_hd_mapping/include
  ${THIRDPARTY_DIRECTORY}
  ${THIRDPARTY_DIRECTORY}/glm
  ${EIGEN3_INCLUDE_DIR}
  ${THIRDPARTY_DIRECTORY}/imgui
  ${THIRDPARTY_DIRECTORY}/imgui/backends
  ${THIRDPARTY_DIRECTORY}/ImGuizmo
  ${THIRDPARTY_DIRECTORY}/glew-cmake/include
  ${FREEGLUT_INCLUDE_DIR}
  ${THIRDPARTY_DIRECTORY}/json/include
  ${THIRDPARTY_DIRECTORY}/portable-file-dialogs-master
  ${LASZIP_INCLUDE_DIR}/LASzip/include
  ${THIRDPARTY_DIRECTORY}/observation_equations/codes
  ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp)

target_link_libraries(
  downsample
  PRIVATE vqf
  unordered_dense::unordered_dense
  spdlog::spdlog
  ${FREEGLUT_LIBRARY}
  ${OPENGL_gl_LIBRARY}
  OpenGL::GLU
  ${PLATFORM_LASZIP_LIB}
  ${CORE_LIBRARIES}
  ${GUI_LIBRARIES}
  ${PLATFORM_MISCELLANEOUS_LIBS}
  ${GLEW_LIBRARY})

hdmapping_copy_runtime_dlls(downsample)

if (MSVC)
    target_compile_options(downsample PRIVATE /bigobj /fp:precise)
else()
    target_compile_options(downsample PRIVATE -ffp-contract=off)
endif()

hdmapping_install_app(downsample)
