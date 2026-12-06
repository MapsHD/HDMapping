if(NOT dlls)
    return()
endif()

file(LOCK "${lock_file}" GUARD PROCESS)
execute_process(
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different ${dlls} "${destination}"
    COMMAND_ERROR_IS_FATAL ANY)
