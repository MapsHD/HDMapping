# Step 1 must reject malformed TOML before it tries to load the recording (MapsHD/HDMapping#381).
string(RANDOM suffix)
set(work "${CMAKE_CURRENT_BINARY_DIR}/step1_invalid_toml_${suffix}")
file(MAKE_DIRECTORY "${work}/input")
file(WRITE "${work}/invalid.toml" "[ablation study]\n")

execute_process(
    COMMAND ${LAUNCHER} "${STEP1}" "${work}/input" "${work}/invalid.toml" "${work}/out"
    RESULT_VARIABLE status
    OUTPUT_VARIABLE log ERROR_VARIABLE log)

# An empty recording also returns 1, but only after creating a failure report.
if(NOT status STREQUAL "1" OR NOT log MATCHES "Parsing failed"
   OR log MATCHES "Parameters loaded OK|Sanitizer|runtime error:" OR EXISTS "${work}/out")
    message(FATAL_ERROR "Expected Step 1 to reject invalid TOML before loading data (exit ${status})\n${log}")
endif()
file(REMOVE_RECURSE "${work}")
