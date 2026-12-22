cmake_minimum_required(VERSION 4.0.0)

project(multi_session_registration_tests)

# Unit tests for step 3's SessionStore and project file (.mjp) reading and writing. Compiles those sources, not the
# whole app; core_no_gui provides Session. Uses doctest, same as shared/tests.
add_executable(multi_session_registration_tests
    test_session_store.cpp
    test_project_file.cpp
    ../session_store.cpp
    ../project_file.cpp
)

target_include_directories(multi_session_registration_tests PRIVATE
    ${THIRDPARTY_DIRECTORY}/doctest
    ${REPOSITORY_DIRECTORY}/core/include
    ${THIRDPARTY_DIRECTORY}
    ${EIGEN3_INCLUDE_DIR}
    ${THIRDPARTY_DIRECTORY}/json/include
    ${LASZIP_INCLUDE_DIR}/LASzip/include
)

target_link_libraries(multi_session_registration_tests PRIVATE
    core_no_gui
    ${PLATFORM_LASZIP_LIB}
    ${PLATFORM_MISCELLANEOUS_LIBS}
)

if (MSVC)
    target_compile_definitions(multi_session_registration_tests PRIVATE _USE_MATH_DEFINES)
    target_compile_options(multi_session_registration_tests PRIVATE /bigobj)
endif()

include(CTest)
add_test(NAME multi_session_registration_tests COMMAND multi_session_registration_tests)

# The sanitizer job runs the headless Step 3 entry point on sessions produced by Step 1.
add_executable(step3_session_test EXCLUDE_FROM_ALL
    ../multi_session_registration_no_gui.cpp
    ../project_file.cpp
    ../session_store.cpp
)
target_compile_definitions(step3_session_test PRIVATE WITH_GUI=0)
target_include_directories(step3_session_test PRIVATE
    $<TARGET_PROPERTY:multi_session_registration_step_3,INCLUDE_DIRECTORIES>)
target_link_libraries(step3_session_test PRIVATE core_no_gui core_pfd vqf
    ${PLATFORM_LASZIP_LIB} ${PLATFORM_MISCELLANEOUS_LIBS} spdlog::spdlog)
