include_guard()

if(WIN32)
    set(PLATFORM_MISCELLANEOUS_LIBS TBB::tbb)
    set(PLATFORM_LASZIP_LIB laszip3)
else()
    set(PLATFORM_MISCELLANEOUS_LIBS TBB::tbb)
    set(PLATFORM_LASZIP_LIB laszip)
endif()

# Targets sharing bin/<config> must not overwrite the same DLL concurrently.
function(hdmapping_copy_runtime_dlls target)
    if(NOT WIN32)
        return()
    endif()

    set(runtime_target "${target}")
    if(ARGC GREATER 1)
        set(runtime_target "${ARGV1}")
    endif()

    add_custom_command(TARGET "${target}" POST_BUILD
        COMMAND "${CMAKE_COMMAND}"
            "-Ddlls=$<TARGET_RUNTIME_DLLS:${runtime_target}>"
            "-Ddestination=$<TARGET_FILE_DIR:${runtime_target}>"
            "-Dlock_file=${CMAKE_BINARY_DIR}/CMakeFiles/hdmapping-runtime-dlls-$<CONFIG>.lock"
            -P "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/copy_runtime_dlls.cmake"
        VERBATIM)
endfunction()
