cmake_minimum_required(VERSION 4.0.0)

project(multi_view_tls_registration_step_2)

# Source files
#
# multi_view_tls_registration_gui.cpp is raylib-based: the GLUT-window-and-
# input-loop and point-cloud/loop-closure rendering code that used to go
# through core's own legacy-GL PointCloud::render()/PointClouds::render()
# now uses Core/raylib_render.hpp's ScanRenderer instead. Its
# camera/picking/mini-compass/misc-ImGui-widget API -- once its own local
# rl_utils.cpp/rl_utils.h, before that <Core/utils.hpp> -- is folded directly
# into multi_view_tls_registration_gui.cpp now (everything in rl_utils.h/.cpp
# turned out to only ever be used there) plus raylib_widgets, shared with the
# camera_lidar_* apps (OrbitCamera's Euler mode, the Euler center-of-rotation
# dialog, app-shell scaffolding, double-precision ray/plane math) -- see that
# file's own top-of-section comment.
#
# perform_experiment.cpp still #includes GLUT/glew/imgui-GLUT-backend headers,
# but never calls anything from them (verified: no glut*/GL_*/ImGui_Impl*
# symbols referenced in its body) -- those are dead includes left as-is, kept
# resolvable via the include dirs below rather than editing that file.
set(SOURCES
    multi_view_tls_registration.cpp perform_experiment.cpp
    multi_view_tls_registration_gui.cpp multi_view_tls_registration.h
    ../lidar_odometry_step_1/lidar_odometry_utils.cpp
    bow_loop_closure_detector.h bow_loop_closure_detector.cpp
)

# Windows: add resource file
if(WIN32)
    list(APPEND SOURCES "resource.rc")
endif()

add_executable(
  multi_view_tls_registration_step_2 ${SOURCES}
  )

# FBOW_VOCABULARY_PATH: absolute source-tree path to the bundled ORB
# vocabulary, baked in at configure time (dev-build convenience; a packaged
# install would instead copy the file next to the binary and resolve it
# relative to argv[0]).
set(FBOW_VOCAB_SRC "${THIRDPARTY_DIRECTORY}/fbow/vocabularies/orb_mur.fbow")

add_custom_command(TARGET multi_view_tls_registration_step_2 POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory
        "$<TARGET_FILE_DIR:multi_view_tls_registration_step_2>/vocabularies"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${FBOW_VOCAB_SRC}"
        "$<TARGET_FILE_DIR:multi_view_tls_registration_step_2>/vocabularies/orb_mur.fbow"
    COMMENT "Copying ORB vocabulary next to binary"
    VERBATIM)

target_compile_definitions(multi_view_tls_registration_step_2 PRIVATE
    -DWITH_GUI=1
    -DFBOW_VOCABULARY_PATH="vocabularies/orb_mur.fbow")

target_include_directories(
          multi_view_tls_registration_step_2
          PRIVATE include
          ${REPOSITORY_DIRECTORY}/core/include
          ${EIGEN3_INCLUDE_DIR}
          ${THIRDPARTY_DIRECTORY}
          ${THIRDPARTY_DIRECTORY}/glm
          # For perform_experiment.cpp's unused-but-still-#included glm/GLUT/
          # glew/imgui-GLUT-backend headers (see note above) -- not otherwise
          # needed now that rendering goes through core_raylib.
          ${THIRDPARTY_DIRECTORY}/imgui
          ${THIRDPARTY_DIRECTORY}/imgui/backends
          ${THIRDPARTY_DIRECTORY}/glew-cmake/include
          ${FREEGLUT_INCLUDE_DIR}
          ${THIRDPARTY_DIRECTORY}/json/include
          ${THIRDPARTY_DIRECTORY}/portable-file-dialogs-master
          ${LASZIP_INCLUDE_DIR}/LASzip/include
          ${THIRDPARTY_DIRECTORY}/observation_equations/codes
          ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp
          ${EXTERNAL_LIBRARIES_DIRECTORY}/include
          ${FBOW_INCLUDE_DIR}
          ${OpenCV_INCLUDE_DIRS})

  target_link_libraries(
          multi_view_tls_registration_step_2
          PRIVATE
          # core_raylib brings in core + raylib transitively (PUBLIC link,
          # see core/CMakeLists.txt) -- ScanRenderer (the GPU point-cloud
          # renderer this app uses) lives there. FREEGLUT_LIBRARY is linked
          # PUBLIC by core_raylib rather than here, so it lands correctly
          # ordered relative to libcore.a on the final link line -- see the
          # comment there for why.
          core_raylib
          raylib_widgets
          imgui_raylib
          rlimgui
          imguizmo_raylib
          WGS84toCartesian
          wgs84_do_puwg92
          unordered_dense::unordered_dense
          spdlog::spdlog
          ${PLATFORM_LASZIP_LIB}
          ${PLATFORM_MISCELLANEOUS_LIBS}
          PROJ::proj
          fbow
          ${OpenCV_LIBS})

hdmapping_copy_runtime_dlls(multi_view_tls_registration_step_2)

if (MSVC)
    target_compile_options(multi_view_tls_registration_step_2 PRIVATE /bigobj)
endif()

hdmapping_install_app(multi_view_tls_registration_step_2)
