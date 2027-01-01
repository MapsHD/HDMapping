cmake_minimum_required(VERSION 4.0.0)

project(core)

set(CORE_BASE_SOURCES
    src/color_las_loader.cpp
    src/control_point_importer.cpp
    src/control_points.cpp
    src/georeferenced_export.cpp
    src/gnss.cpp
    src/gnss_filter.cpp
    src/ground_control_points.cpp
    src/imu_preintegration.cpp
    src/imu_rest_detection.cpp
    src/instrument_offset.cpp
    src/kml_control_point_importer.cpp
    src/kml_placemarks.cpp
    src/lidar_hessian.cpp
    src/nmea.cpp
    src/observation_picking.cpp
    src/point_cloud.cpp
    src/point_clouds.cpp
    src/session.cpp
    src/trajectory_metadata.cpp
    src/tum.cpp
   # # src/utils.cpp # TODO(mwlasiuk) : broken AF ...
)

# core_math holds the registration/optimization sources with auto-generated Jacobian headers (up to ~24k chars/line, expensive to compile); built once as a static lib shared by core and core_no_gui since none of it branches on WITH_GUI.
# hash_utils.cpp lives here (not CORE_BASE_SOURCES) because pair_wise_iterative_closest_point.cpp needs get_rgd_index_3d() from it -- keeping both in the same archive avoids a circular static-lib link dependency between core_math and core/core_no_gui.
set(CORE_MATH_SOURCES
    src/hash_utils.cpp
    src/icp.cpp
    src/ndt.cpp
    src/optimization_point_to_point_source_to_target.cpp
    src/optimize_distance_point_to_plane_source_to_target.cpp
    src/optimize_plane_to_plane_source_to_target.cpp
    src/optimize_point_to_plane_source_to_target.cpp
    src/optimize_point_to_projection_onto_plane_source_to_target.cpp
    src/pair_wise_iterative_closest_point.cpp
    src/pose_graph_loop_closure.cpp
    src/pose_graph_slam.cpp
    src/registration_plane_feature.cpp
    src/point_cloud_evaluation.cpp
)

add_library(core_math STATIC ${CORE_MATH_SOURCES})
target_compile_definitions(core_math PRIVATE WITH_GUI=0)
target_link_libraries(core_math PRIVATE PROJ::proj spdlog::spdlog vqf Fusion plycpp ${PLATFORM_MISCELLANEOUS_LIBS})
target_include_directories(core_math PRIVATE
    include
    ${EIGEN3_INCLUDE_DIR}
    ${LASZIP_INCLUDE_DIR}/LASzip/include
    ${THIRDPARTY_DIRECTORY}/json/include
    ${THIRDPARTY_DIRECTORY}/observation_equations/codes
    ${EXTERNAL_LIBRARIES_DIRECTORY}/include
    ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp
    ${THIRDPARTY_DIRECTORY}/Fusion/Fusion
)
set_target_properties(core_math PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(NOT MSVC)
    # DWARF generation for these auto-generated Jacobian expression trees dominates -g compile time far more than -O2 codegen, so RelWithDebInfo builds this target without -g.
    target_compile_options(core_math PRIVATE $<$<CONFIG:RelWithDebInfo>:-g0>)
endif()

# core_pfd -- native file/folder picker dialogs (mandeye::fd, wrapping
# portable-file-dialogs), split out of core into its own minimal
# target so non-core GUI consumers (the camera_lidar_* apps, via calib_core)
# can reuse it without linking core_math/PROJ/vqf/Fusion/plycpp/
# imgui/ImGuizmo, none of which pfd_wrapper.cpp
# actually needs.
add_library(core_pfd STATIC src/pfd_wrapper.cpp)
target_include_directories(core_pfd PUBLIC include)
target_include_directories(core_pfd PRIVATE ${THIRDPARTY_DIRECTORY}/portable-file-dialogs-master)
target_link_libraries(core_pfd PRIVATE spdlog::spdlog)
set_target_properties(core_pfd PROPERTIES POSITION_INDEPENDENT_CODE ON)

# core_e57 -- E57 point-cloud read/write (mandeye::e57io, wrapping libE57Format
# + Xerces-C). Split out like core_pfd so the camera_lidar_* apps (which link
# calib_core, not core) can use E57 export without pulling in core_math/PROJ/
# the rest. Linked PUBLIC into core/core_no_gui below, so existing core
# consumers still get mandeye::e57io transparently.
add_library(core_e57 STATIC src/e57_utils.cpp)
target_include_directories(core_e57 PUBLIC include ${LIBE57FORMAT_INCLUDE_DIR})
target_include_directories(core_e57 PRIVATE ${EIGEN3_INCLUDE_DIR})
target_link_libraries(core_e57 PUBLIC E57Format PRIVATE spdlog::spdlog)
set_target_properties(core_e57 PROPERTIES POSITION_INDEPENDENT_CODE ON)

# kml_placemarks.cpp uses stb_image.h's zlib inflater to unpack KMZ files.
set_source_files_properties(src/kml_placemarks.cpp PROPERTIES INCLUDE_DIRECTORIES ${THIRDPARTY_DIRECTORY})

function(add_core_target target_name)
    add_library(${target_name} STATIC ${CORE_BASE_SOURCES})
    # core_e57 (PUBLIC) provides mandeye::e57io + pulls E57Format/Xerces-C onto
    # the final link line for consumers that call it.
    target_link_libraries(${target_name} PRIVATE core_math ${PLATFORM_LASZIP_LIB} ${PLATFORM_MISCELLANEOUS_LIBS} PROJ::proj spdlog::spdlog vqf Fusion plycpp PUBLIC core_e57)
    target_include_directories(${target_name} PRIVATE
        include
        ${EIGEN3_INCLUDE_DIR}
        ${LASZIP_INCLUDE_DIR}/LASzip/include
        ${THIRDPARTY_DIRECTORY}/json/include
        ${THIRDPARTY_DIRECTORY}/observation_equations/codes
        ${EXTERNAL_LIBRARIES_DIRECTORY}/include
        ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp
        ${THIRDPARTY_DIRECTORY}/Fusion/Fusion
    )
endfunction()

# core_no_gui is used by the unit tests and the console tools only - if they are not built, do not waste time building it
if(BUILD_TESTING OR BUILD_WITH_CLI_TOOLS)
    add_core_target(core_no_gui)

    target_precompile_headers(core_no_gui
        PRIVATE include/pch/pch.h
    )

    set_target_properties(core_no_gui PROPERTIES
        POSITION_INDEPENDENT_CODE ON)
endif()

add_core_target(core)
target_link_libraries(core PUBLIC core_pfd)
if(APPLE)
    target_sources(core PRIVATE src/processing_activity.mm)
    set_source_files_properties(src/processing_activity.mm PROPERTIES SKIP_PRECOMPILE_HEADERS ON COMPILE_OPTIONS "-fobjc-arc")
    target_link_libraries(core PRIVATE "-framework Foundation")
endif()

target_precompile_headers(core
        PRIVATE include/pch/pch.h
)

# core_gui -- ImGui windows that edit core data (<Core/core_gui.h>), used by step 2. Separate from core so that core
# doesn't depend on ImGui.
add_library(core_gui STATIC
    src/control_points_gui.cpp
    src/ground_control_points_gui.cpp
    src/manual_loop_closure_gui.cpp
)
target_include_directories(core_gui PRIVATE
    include
    ${EIGEN3_INCLUDE_DIR}
    ${LASZIP_INCLUDE_DIR}/LASzip/include
    ${THIRDPARTY_DIRECTORY}/observation_equations/codes
)
target_link_libraries(core_gui PUBLIC core imgui_raylib PRIVATE core_math ${PLATFORM_LASZIP_LIB} ${PLATFORM_MISCELLANEOUS_LIBS})
set_target_properties(core_gui PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ============================================================================
# core_raylib -- shared raylib rendering/camera/picking infrastructure
# (ScanRenderer, OrbitCamera, picking, the compass overlay), used by
# apps/multi_view_tls_registration (step2, raylib-based) and any future
# raylib-based HDMapping GUI. This is the raylib-app equivalent of
# core/src/utils.cpp's role for the remaining GLUT apps. Kept as a separate
# target (not merged into `core`/`core_no_gui` above) so that raylib is never
# a dependency of apps that still use GLUT.
# ============================================================================
add_library(core_raylib STATIC src/raylib_render.cpp src/cloud_accumulator.cpp)
target_compile_definitions(core_raylib PRIVATE WITH_GUI=1)
target_include_directories(core_raylib PRIVATE
    include
    ${EIGEN3_INCLUDE_DIR}
    ${LASZIP_INCLUDE_DIR}/LASzip/include
    ${THIRDPARTY_DIRECTORY}/json/include
    ${THIRDPARTY_DIRECTORY}/observation_equations/codes
    ${EXTERNAL_LIBRARIES_DIRECTORY}/include
    ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp
    ${THIRDPARTY_DIRECTORY}/Fusion/Fusion
    # raylib_widgets/include/RaylibWidgets/Shaders.h -- shared GLSL colormap
    # snippet spliced into raylib_render.cpp's fragment shader. Header-only,
    # so just the include dir is needed here, not a full raylib_widgets link
    # (which would add imgui_raylib as a new transitive core_raylib dependency).
    ${REPOSITORY_DIRECTORY}/raylib_widgets/include
)
# PUBLIC: consumers (apps/multi_view_tls_registration) get core's
# Session/PointCloud types and raylib/rlgl/raymath transitively just by
# linking core_raylib. This target only needs raylib itself (rlgl,
# raymath, glad) -- rlImGui/Dear ImGui are used by the app's own panel
# code, not by raylib_render.cpp, so they're linked by the app directly.
target_link_libraries(core_raylib PUBLIC core raylib)
# ============================================================================
# core_raylib_utils -- raylib replacement for the camera/input/immediate-mode
# parts of core/src/utils.cpp (<Core/raylib_utils.hpp>: same names as
# <Core/utils.hpp>, camera state in raylib_widgets::OrbitCamera), shared by the
# raylib-based apps that were ported off GLUT with their code otherwise kept
# as-is (lidar_odometry_step_1, mandeye_raw_data_viewer, step 3). Separate
# from core_raylib because it needs ImGui (rlImGui, raylib_widgets), which
# core_raylib deliberately doesn't depend on.
# ============================================================================
add_library(core_raylib_utils STATIC src/raylib_utils.cpp src/raylib_taskbar_win.cpp)
target_compile_definitions(core_raylib_utils PRIVATE WITH_GUI=1)
target_include_directories(core_raylib_utils PRIVATE
    include
    ${EIGEN3_INCLUDE_DIR}
    ${LASZIP_INCLUDE_DIR}/LASzip/include
    ${THIRDPARTY_DIRECTORY}/json/include
    ${THIRDPARTY_DIRECTORY}/observation_equations/codes
    ${EXTERNAL_LIBRARIES_DIRECTORY}/include
)
target_link_libraries(core_raylib_utils PUBLIC core_raylib raylib_widgets rlimgui imgui_raylib)

# ImGui views and widgets shared by steps 1, 2 and 3. Not in core_raylib, which does not depend on ImGui, nor in
# core_raylib_utils, whose function names step 2 defines itself.
add_library(core_raylib_gui STATIC
    src/lidar_constraints_panel.cpp
    src/lidar_constraints_view.cpp
    src/lidar_hessian_gui.cpp
)
target_compile_definitions(core_raylib_gui PRIVATE WITH_GUI=1)
target_include_directories(core_raylib_gui PRIVATE
    include
    ${EIGEN3_INCLUDE_DIR}
    ${LASZIP_INCLUDE_DIR}/LASzip/include
    ${THIRDPARTY_DIRECTORY}/json/include
    ${THIRDPARTY_DIRECTORY}/observation_equations/codes
    ${EXTERNAL_LIBRARIES_DIRECTORY}/include
    ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp
    ${THIRDPARTY_DIRECTORY}/Fusion/Fusion
)
target_link_libraries(core_raylib_gui PUBLIC core_raylib raylib_widgets imgui_raylib implot_raylib)
