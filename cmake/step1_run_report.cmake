# Shared by the odometry applications and viewers/calibration tools.
add_library(step1_run_report STATIC
    ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/run_report.cpp
    ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1/run_report.h
)
target_include_directories(step1_run_report PUBLIC
    ${REPOSITORY_DIRECTORY}/apps/lidar_odometry_step_1
    ${THIRDPARTY_DIRECTORY}/json/include
)
target_compile_features(step1_run_report PUBLIC cxx_std_20)
target_link_libraries(step1_run_report PUBLIC Threads::Threads)
if(WIN32)
    target_link_libraries(step1_run_report PRIVATE psapi pdh)
endif()
