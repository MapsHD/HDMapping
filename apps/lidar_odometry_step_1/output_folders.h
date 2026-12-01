#pragma once

#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>

// Where step 1 writes besides its results: the cache, a per-run folder of intermediate point files (gigabytes for long
// recordings). It goes next to the data unless HD_MAPPING_CACHE_DIR names another folder, or the GUI picks one for the
// session. Before loading, step 1 checks that it can write to the data folder and to the cache location.

//! Where the cache goes.
enum class CacheKind
{
    DataFolder, //!< next to the data
    SystemTemp, //!< std::filesystem::temp_directory_path()
    Custom //!< a folder named by HD_MAPPING_CACHE_DIR or picked in the GUI
};

//! What decided the cache location.
enum class CacheSource
{
    Default, //!< nothing set: the data folder
    Environment, //!< HD_MAPPING_CACHE_DIR
    Session //!< picked in the GUI for this session
};

//! A cache location picked in the GUI.
struct CacheChoice
{
    CacheKind kind = CacheKind::DataFolder;
    std::filesystem::path folder; //!< for CacheKind::Custom
};

//! The effective cache location.
struct CacheLocation
{
    std::filesystem::path base; //!< folder the per-run cache folder is created in
    CacheKind kind = CacheKind::DataFolder;
    CacheSource source = CacheSource::Default;
};

//! Thrown when a folder step 1 writes to is not writable, before anything is loaded or written.
class NotWritableError : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

//! The cache location: the session pick if any, else @p environment if not empty, else @p data_folder.
//! @param environment value of HD_MAPPING_CACHE_DIR
//! @param temp_folder system temporary folder, for CacheKind::SystemTemp
CacheLocation resolve_cache_location(
    const std::filesystem::path& data_folder,
    const std::optional<CacheChoice>& session,
    const std::filesystem::path& environment,
    const std::filesystem::path& temp_folder);

//! resolve_cache_location with this process's HD_MAPPING_CACHE_DIR and system temporary folder.
CacheLocation current_cache_location(const std::filesystem::path& data_folder, const std::optional<CacheChoice>& session);

//! The per-run cache folder: cache_<stamp>_<pid> next to the data, <data folder name>_cache_<stamp>_<pid> elsewhere.
//! Cleanup deletes only this folder, never the location it is in.
std::filesystem::path run_cache_folder(
    const CacheLocation& location, const std::filesystem::path& data_folder, const std::string& stamp, long long pid);

//! run_cache_folder for a run of this process starting now (local time stamp YYYYMMDD-HHMMSS).
std::filesystem::path new_run_cache_folder(const CacheLocation& location, const std::filesystem::path& data_folder);

//! Value of HD_MAPPING_CACHE_DIR, empty if it is not set.
std::filesystem::path cache_environment_value();

//! "default", "HD_MAPPING_CACHE_DIR" or "chosen this session".
const char* cache_source_label(CacheSource source);

//! Writes a small file to @p folder, closes it, checks its size and deletes it.
//! @return empty if all of that worked, else which step failed and why
std::string check_writable(const std::filesystem::path& folder);

//! Checks that the data folder and the cache location are writable; creates a missing cache location.
//! @throw NotWritableError naming the folder, where its setting came from and what failed
void check_output_folders(const std::filesystem::path& data_folder, const std::optional<CacheChoice>& session);
