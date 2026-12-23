cmake_minimum_required(VERSION 4.0.0)

project(multi_session_registration_tests)

# Unit tests for step 3's SessionStore, project file (.mjp) reading and writing, and undo stack. Compiles those sources, not the
# whole app; core_no_gui provides Session. Uses doctest, same as shared/tests.
add_executable(multi_session_registration_tests
    test_session_store.cpp
    test_project_file.cpp
    test_undo_stack.cpp
    ../session_store.cpp
    ../project_control_points.cpp
    ../project_file.cpp
    ../undo_stack.cpp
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
    spdlog::spdlog
    ${PLATFORM_LASZIP_LIB}
    ${PLATFORM_MISCELLANEOUS_LIBS}
)

if (MSVC)
    target_compile_definitions(multi_session_registration_tests PRIVATE _USE_MATH_DEFINES)
    target_compile_options(multi_session_registration_tests PRIVATE /bigobj)
endif()

include(CTest)
add_test(NAME multi_session_registration_tests COMMAND multi_session_registration_tests)
