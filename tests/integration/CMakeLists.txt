add_test(NAME step1_invalid_toml
    COMMAND "${CMAKE_COMMAND}"
        "-DSTEP1=$<TARGET_FILE:lidar_odometry_step_1>"
        "-DLAUNCHER=${CMAKE_TEST_LAUNCHER}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/step1_invalid_toml.cmake")
set_tests_properties(step1_invalid_toml PROPERTIES LABELS integration)
