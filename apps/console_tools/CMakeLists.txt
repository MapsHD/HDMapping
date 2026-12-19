cmake_minimum_required(VERSION 4.0.0)

project(console_tools)

add_executable(matrix_mul matrix_mul.cpp)

target_include_directories(
  matrix_mul PRIVATE include ${REPOSITORY_DIRECTORY}/core/include
                     ${EIGEN3_INCLUDE_DIR})

target_link_libraries(matrix_mul PRIVATE ${PLATFORM_MISCELLANEOUS_LIBS} spdlog::spdlog)


add_executable(multiply_timestamps_session_point_cloud_laz multiply_timestamps_session_point_cloud_laz.cpp)

target_include_directories(
  multiply_timestamps_session_point_cloud_laz PRIVATE include ${REPOSITORY_DIRECTORY}/core/include
                     ${EIGEN3_INCLUDE_DIR}
                     ${LASZIP_INCLUDE_DIR}/LASzip/include)

target_link_libraries(multiply_timestamps_session_point_cloud_laz PRIVATE ${PLATFORM_MISCELLANEOUS_LIBS} ${PLATFORM_LASZIP_LIB} spdlog::spdlog)

add_executable(multiply_timestamps_session_trajectory_csv multiply_timestamps_session_trajectory_csv.cpp)

target_include_directories(
  multiply_timestamps_session_trajectory_csv PRIVATE include ${REPOSITORY_DIRECTORY}/core/include
                     ${EIGEN3_INCLUDE_DIR})

target_link_libraries(multiply_timestamps_session_trajectory_csv PRIVATE ${PLATFORM_MISCELLANEOUS_LIBS} spdlog::spdlog)

add_executable(laz_to_ply laz_to_ply.cpp)
target_link_libraries(laz_to_ply PRIVATE ${PLATFORM_LASZIP_LIB} spdlog::spdlog)
target_include_directories(laz_to_ply PRIVATE ${LASZIP_INCLUDE_DIR}/LASzip/include ${PROJECT_BINARY_DIR}/include)

add_executable(laz_to_pcd laz_to_pcd.cpp)
target_link_libraries(laz_to_pcd PRIVATE ${PLATFORM_LASZIP_LIB} spdlog::spdlog)
target_include_directories(laz_to_pcd PRIVATE ${LASZIP_INCLUDE_DIR}/LASzip/include ${PROJECT_BINARY_DIR}/include)

add_executable(pcd_to_laz pcd_to_laz.cpp)
target_link_libraries(pcd_to_laz PRIVATE ${PLATFORM_LASZIP_LIB} spdlog::spdlog)
target_include_directories(pcd_to_laz PRIVATE ${LASZIP_INCLUDE_DIR}/LASzip/include ${PROJECT_BINARY_DIR}/include)

add_executable(laz_to_txt laz_to_txt.cpp)
target_link_libraries(laz_to_txt PRIVATE ${PLATFORM_LASZIP_LIB} spdlog::spdlog)
target_include_directories(laz_to_txt PRIVATE ${LASZIP_INCLUDE_DIR}/LASzip/include ${PROJECT_BINARY_DIR}/include)

# laz_to_mcap: LAZ (+ optional IMU csv, or a whole mandeye session directory)
# -> MCAP/ROS2 bag exporter. Reuses load_point_cloud()/load_imu() from
# lidar_odometry_step_1/lidar_odometry_utils.cpp (not load_data(), which
# additionally drops the first LAZ file's points as part of that app's own
# odometry preprocessing -- wrong for a lossless exporter), so it needs
# TBB/spdlog/laszip/core plus that file's own header-only dependencies
# (glm/toml++/json/observation_equations/vqf), but none of the GUI libs.
add_executable(
  laz_to_mcap laz_to_mcap.cpp
  ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/lidar_odometry_utils.h
  ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/lidar_odometry_utils.cpp
  ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.h ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.cpp
  )

target_include_directories(
  laz_to_mcap
  PRIVATE ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1
          ${REPOSITORY_DIRECTORY}/core/include
          ${REPOSITORY_DIRECTORY}/rosbags
          ${THIRDPARTY_DIRECTORY} # csv.hpp (used by load_imu)
          ${THIRDPARTY_DIRECTORY}/glm
          ${EIGEN3_INCLUDE_DIR}
          ${THIRDPARTY_DIRECTORY}/tomlplusplus/include
          ${THIRDPARTY_DIRECTORY}/json/include
          ${LASZIP_INCLUDE_DIR}/LASzip/include
          ${THIRDPARTY_DIRECTORY}/observation_equations/codes
          ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp)

target_link_libraries(
          laz_to_mcap
          PRIVATE
          mcap
          unordered_dense::unordered_dense
          spdlog::spdlog
          ${PLATFORM_LASZIP_LIB}
          ${PLATFORM_MISCELLANEOUS_LIBS}
          ${CORE_LIBRARIES})

# mcap_to_laz: the inverse of laz_to_mcap -- MCAP/ROS2 bag -> mandeye session
# directory. Needs neither lidar_odometry_utils.cpp nor core: reading is
# rosbags/McapReader and writing is rosbags/MandeyeSessionWriter, so laszip +
# mcap + spdlog (+ header-only Eigen) is the whole dependency set.
#
# McapWriter.cpp is compiled in even though nothing here writes bags: it holds
# the single MCAP_IMPLEMENTATION definition, which McapReader.cpp deliberately
# does not repeat (that would be a duplicate-symbol link error in targets, like
# the unit tests, that use both).
add_executable(
        mcap_to_laz mcap_to_laz.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/McapReader.h ${REPOSITORY_DIRECTORY}/rosbags/McapReader.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.h ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/MandeyeSessionWriter.h ${REPOSITORY_DIRECTORY}/rosbags/MandeyeSessionWriter.cpp
)

target_include_directories(
        mcap_to_laz
        PRIVATE ${REPOSITORY_DIRECTORY}/rosbags
        ${EIGEN3_INCLUDE_DIR}
        ${LASZIP_INCLUDE_DIR}/LASzip/include)

target_link_libraries(
        mcap_to_laz
        PRIVATE
        mcap
        spdlog::spdlog
        ${PLATFORM_LASZIP_LIB}
        ${PLATFORM_MISCELLANEOUS_LIBS})

if (MSVC)
    target_compile_options(mcap_to_laz PRIVATE /bigobj)
endif()

# bag_to_laz / laz_to_bag: the ROS1 bag twins of mcap_to_laz / laz_to_mcap,
# built from the same sources with a define that swaps the reader (writer) for
# rosbags/Ros1Bag -- no ROS installation needed. Reading compressed chunks needs
# ros1bag_compression and mcap (see cmake/dependencies.cmake).
add_executable(
        bag_to_laz mcap_to_laz.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/Ros1Bag.h ${REPOSITORY_DIRECTORY}/rosbags/Ros1Bag.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.h ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/MandeyeSessionWriter.h ${REPOSITORY_DIRECTORY}/rosbags/MandeyeSessionWriter.cpp
)
target_compile_definitions(bag_to_laz PRIVATE HDMAPPING_IMPORT_ROS1_BAG)
target_include_directories(
        bag_to_laz
        PRIVATE ${REPOSITORY_DIRECTORY}/rosbags
        ${EIGEN3_INCLUDE_DIR}
        ${LASZIP_INCLUDE_DIR}/LASzip/include)
target_link_libraries(
        bag_to_laz
        PRIVATE
        mcap
        ros1bag_compression
        spdlog::spdlog
        ${PLATFORM_LASZIP_LIB}
        ${PLATFORM_MISCELLANEOUS_LIBS})

add_executable(
        laz_to_bag laz_to_mcap.cpp
        ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/lidar_odometry_utils.h
        ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/lidar_odometry_utils.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/Ros1Bag.h ${REPOSITORY_DIRECTORY}/rosbags/Ros1Bag.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.h ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.cpp
)
target_compile_definitions(laz_to_bag PRIVATE HDMAPPING_EXPORT_ROS1_BAG)
target_include_directories(
        laz_to_bag
        PRIVATE ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1
        ${REPOSITORY_DIRECTORY}/core/include
        ${REPOSITORY_DIRECTORY}/rosbags
        ${THIRDPARTY_DIRECTORY} # csv.hpp (used by load_imu)
        ${THIRDPARTY_DIRECTORY}/glm
        ${EIGEN3_INCLUDE_DIR}
        ${THIRDPARTY_DIRECTORY}/tomlplusplus/include
        ${THIRDPARTY_DIRECTORY}/json/include
        ${LASZIP_INCLUDE_DIR}/LASzip/include
        ${THIRDPARTY_DIRECTORY}/observation_equations/codes
        ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp)
target_link_libraries(
        laz_to_bag
        PRIVATE
        mcap
        ros1bag_compression
        unordered_dense::unordered_dense
        spdlog::spdlog
        ${PLATFORM_LASZIP_LIB}
        ${PLATFORM_MISCELLANEOUS_LIBS}
        ${CORE_LIBRARIES})

if (MSVC)
    target_compile_options(bag_to_laz PRIVATE /bigobj)
    target_compile_options(laz_to_bag PRIVATE /bigobj)
endif()

# ouster_pcap_to_laz: Ouster pcap + metadata JSON -> mandeye session directory.
# Same writer as mcap_to_laz; the pcap/packet decoding is rosbags/OusterPcapReader,
# so laszip + nlohmann json + spdlog is the whole dependency set.
add_executable(
        ouster_pcap_to_laz ouster_pcap_to_laz.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/OusterPcapReader.h ${REPOSITORY_DIRECTORY}/rosbags/OusterPcapReader.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/PcapUdpReader.h ${REPOSITORY_DIRECTORY}/rosbags/PcapUdpReader.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/MandeyeSessionWriter.h ${REPOSITORY_DIRECTORY}/rosbags/MandeyeSessionWriter.cpp
)

target_include_directories(
        ouster_pcap_to_laz
        PRIVATE ${REPOSITORY_DIRECTORY}/rosbags
        ${THIRDPARTY_DIRECTORY}/json/include
        ${LASZIP_INCLUDE_DIR}/LASzip/include)

target_link_libraries(
        ouster_pcap_to_laz
        PRIVATE
        spdlog::spdlog
        hdmapping_zstd
        ${PLATFORM_LASZIP_LIB}
        ${PLATFORM_MISCELLANEOUS_LIBS})

if (MSVC)
    target_compile_options(laz_to_mcap PRIVATE /bigobj)
endif()

# hesai_pcap_to_laz: a recording -> mandeye session directory, read through the recording sources
# (recording_sources/) exactly as lidar_odometry_step_1 reads it: Hesai .pcap / .pcap.zstd captures or a lidar_recorder
# session, or any other registered kind. The kinds register themselves, so their files are compiled in here.
include(${REPOSITORY_DIRECTORY}/recording_sources/recording_sources.cmake)
add_executable(
        hesai_pcap_to_laz hesai_pcap_to_laz.cpp
        ${RECORDING_SOURCE_FILES}
        ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/lidar_odometry_utils.h
        ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/lidar_odometry_utils.cpp
        ${REPOSITORY_DIRECTORY}/rosbags/MandeyeSessionWriter.h ${REPOSITORY_DIRECTORY}/rosbags/MandeyeSessionWriter.cpp
)

target_include_directories(
        hesai_pcap_to_laz
        PRIVATE ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1
        ${REPOSITORY_DIRECTORY}/recording_sources
        ${REPOSITORY_DIRECTORY}/rosbags
        ${REPOSITORY_DIRECTORY}/core/include
        ${THIRDPARTY_DIRECTORY}
        ${THIRDPARTY_DIRECTORY}/glm
        ${EIGEN3_INCLUDE_DIR}
        ${THIRDPARTY_DIRECTORY}/tomlplusplus/include
        ${THIRDPARTY_DIRECTORY}/json/include
        ${LASZIP_INCLUDE_DIR}/LASzip/include
        ${THIRDPARTY_DIRECTORY}/observation_equations/codes
        ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp)

target_link_libraries(
        hesai_pcap_to_laz
        PRIVATE
        ${RECORDING_SOURCE_LIBRARIES}
        unordered_dense::unordered_dense
        spdlog::spdlog
        ${PLATFORM_LASZIP_LIB}
        ${PLATFORM_MISCELLANEOUS_LIBS}
        ${CORE_LIBRARIES}
        imgui_raylib) # the bag kinds' option forms (bag_source_ui.cpp)

# bow_loop_closure_detect: headless verification tool for the automatic
# image-based (fbow) loop closure detector shared with step 2's GUI --
# loads a step-2 session + a CAMERA_0 folder and prints candidate pairs as
# CSV, without needing the interactive GUI. Links core_no_gui (WITH_GUI=0)
# since it only needs PointClouds/Session, not the ImGui-dependent
# ManualPoseGraphLoopClosure/observation_picking pieces core (WITH_GUI=1)
# adds.
add_executable(
  bow_loop_closure_detect bow_loop_closure_detect.cpp
  ${REPOSITORY_DIRECTORY}/apps/multi_view_tls_registration/bow_loop_closure_detector.h
  ${REPOSITORY_DIRECTORY}/apps/multi_view_tls_registration/bow_loop_closure_detector.cpp
)

target_compile_definitions(bow_loop_closure_detect PRIVATE
    WITH_GUI=0
    -DFBOW_VOCABULARY_PATH="${THIRDPARTY_DIRECTORY}/fbow/vocabularies/orb_mur.fbow")

target_include_directories(
  bow_loop_closure_detect PRIVATE
  ${REPOSITORY_DIRECTORY}/core/include
  ${REPOSITORY_DIRECTORY}/apps/multi_view_tls_registration
  ${EIGEN3_INCLUDE_DIR}
  ${LASZIP_INCLUDE_DIR}/LASzip/include
  ${THIRDPARTY_DIRECTORY}/json/include
  ${THIRDPARTY_DIRECTORY}/observation_equations/codes
  ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp
  ${THIRDPARTY_DIRECTORY}/Fusion/Fusion
  ${EXTERNAL_LIBRARIES_DIRECTORY}/include
  ${FBOW_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS})

target_link_libraries(
  bow_loop_closure_detect PRIVATE
  core_no_gui
  fbow
  ${OpenCV_LIBS}
  ${PLATFORM_LASZIP_LIB}
  vqf
  Fusion
  ${PLATFORM_MISCELLANEOUS_LIBS}
  spdlog::spdlog)

# session_to_mcap: a processed lidar_odometry_step_1 session (session.json)
# -> MCAP exporter (undistorted lidar in the map frame + /tf map->lidar,
# optionally /imu re-read from the original recording via --raw-dir). Unlike
# laz_to_mcap it touches Core::Session, whose layout branches on WITH_GUI (see
# core/CMakeLists.txt's add_core_target) -- so this links core_no_gui, not
# ${CORE_LIBRARIES} (= core, the WITH_GUI=1 build laz_to_mcap gets away with
# only because it never includes Core/session.h). Mirrors the include/link set
# apps/lidar_odometry_step_1/tests uses to combine lidar_odometry_utils.cpp
# with core_no_gui in one binary.
add_executable(
  session_to_mcap session_to_mcap.cpp
  ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/lidar_odometry_utils.h
  ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/lidar_odometry_utils.cpp
  ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.h ${REPOSITORY_DIRECTORY}/rosbags/McapWriter.cpp
  )

target_include_directories(
  session_to_mcap
  PRIVATE ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1
          ${REPOSITORY_DIRECTORY}/core/include
          ${REPOSITORY_DIRECTORY}/rosbags
          ${THIRDPARTY_DIRECTORY} # csv.hpp (used by load_imu)
          ${THIRDPARTY_DIRECTORY}/glm
          ${EIGEN3_INCLUDE_DIR}
          ${THIRDPARTY_DIRECTORY}/tomlplusplus/include
          ${THIRDPARTY_DIRECTORY}/json/include
          ${LASZIP_INCLUDE_DIR}/LASzip/include
          ${THIRDPARTY_DIRECTORY}/observation_equations/codes
          ${THIRDPARTY_DIRECTORY}/vqf/vqf/cpp
          ${THIRDPARTY_DIRECTORY}/Fusion/Fusion)

target_link_libraries(
          session_to_mcap
          PRIVATE
          mcap
          core_no_gui
          vqf
          Fusion
          unordered_dense::unordered_dense
          spdlog::spdlog
          UTL::include
          ${PLATFORM_LASZIP_LIB}
          ${PLATFORM_MISCELLANEOUS_LIBS})

if (MSVC)
    target_compile_options(session_to_mcap PRIVATE /bigobj)
endif()

# session_intensity_panoramas: a session's lidar intensity rendered as 360-degree
# panoramas seen from the lidar, one every N seconds, named like camera frames
# (intensity_<ns>.jpg) so the BoW loop closure can use them. Reads Core::Session,
# so it links core_no_gui (WITH_GUI=0) like session_to_mcap.
add_executable(session_intensity_panoramas session_intensity_panoramas.cpp)

target_compile_definitions(session_intensity_panoramas PRIVATE WITH_GUI=0)

target_include_directories(
  session_intensity_panoramas PRIVATE
  ${REPOSITORY_DIRECTORY}/core/include
  ${EIGEN3_INCLUDE_DIR}
  ${LASZIP_INCLUDE_DIR}/LASzip/include
  ${THIRDPARTY_DIRECTORY}/json/include
  ${THIRDPARTY_DIRECTORY}/observation_equations/codes
  ${OpenCV_INCLUDE_DIRS})

target_link_libraries(
  session_intensity_panoramas PRIVATE
  core_no_gui
  ${OpenCV_LIBS}
  ${PLATFORM_LASZIP_LIB}
  ${PLATFORM_MISCELLANEOUS_LIBS}
  spdlog::spdlog)

if (MSVC)
    target_compile_definitions(session_intensity_panoramas PRIVATE _USE_MATH_DEFINES)
endif()

# downsample_laz: voxel-grid downsampling of one point cloud or of all point
# clouds of a session, copied to a new folder. Reads the session file as plain
# JSON, so laszip + nlohmann json + spdlog is the whole dependency set.
add_executable(downsample_laz downsample_laz.cpp)

target_include_directories(
  downsample_laz PRIVATE
  ${REPOSITORY_DIRECTORY}/shared/include
  ${THIRDPARTY_DIRECTORY}/json/include
  ${LASZIP_INCLUDE_DIR}/LASzip/include)

target_link_libraries(downsample_laz PRIVATE ${PLATFORM_LASZIP_LIB} ${PLATFORM_MISCELLANEOUS_LIBS} spdlog::spdlog)

# These are built whenever BUILD_WITH_CLI_TOOLS is ON (the default), so they
# ship in the DEB package alongside the GUI apps.
hdmapping_install_app(
  matrix_mul
  multiply_timestamps_session_point_cloud_laz
  multiply_timestamps_session_trajectory_csv
  laz_to_ply
  laz_to_pcd
  pcd_to_laz
  laz_to_txt
  laz_to_mcap
  mcap_to_laz
  ouster_pcap_to_laz
  hesai_pcap_to_laz
  downsample_laz
  session_intensity_panoramas
  session_to_mcap)
