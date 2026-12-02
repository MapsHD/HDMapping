#include "output_folders.h"

#include <cerrno>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <system_error>

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

namespace fs = std::filesystem;

static long long current_pid()
{
#ifdef _WIN32
    return _getpid();
#else
    return getpid();
#endif
}

CacheLocation resolve_cache_location(
    const fs::path& data_folder, const std::optional<CacheChoice>& session, const fs::path& environment, const fs::path& temp_folder)
{
    CacheLocation location;
    CacheChoice choice;
    if (session)
    {
        choice = *session;
        location.source = CacheSource::Session;
    }
    else if (!environment.empty())
    {
        choice = { CacheKind::Custom, environment };
        location.source = CacheSource::Environment;
    }
    location.kind = choice.kind;
    switch (choice.kind)
    {
    case CacheKind::DataFolder:
        location.base = data_folder;
        break;
    case CacheKind::SystemTemp:
        location.base = temp_folder;
        break;
    case CacheKind::Custom:
        location.base = choice.folder;
        break;
    }
    return location;
}

CacheLocation current_cache_location(const fs::path& data_folder, const std::optional<CacheChoice>& session)
{
    std::error_code error;
    const fs::path temp = fs::temp_directory_path(error);
    return resolve_cache_location(data_folder, session, cache_environment_value(), error ? fs::path{} : temp);
}

fs::path run_cache_folder(const CacheLocation& location, const fs::path& data_folder, const std::string& stamp, long long pid)
{
    const std::string name = "cache_" + stamp + "_" + std::to_string(pid);
    if (location.kind == CacheKind::DataFolder)
        return data_folder / name;
    // the data folder's name tells which recording a folder in a shared location belongs to
    const fs::path folder = data_folder.has_filename() ? data_folder : data_folder.parent_path();
    fs::path prefixed = folder.filename();
    if (prefixed.empty())
        return location.base / name;
    prefixed += "_" + name;
    return location.base / prefixed;
}

fs::path new_run_cache_folder(const CacheLocation& location, const fs::path& data_folder)
{
    const std::time_t now = std::time(nullptr);
    std::tm local{};
#ifdef _WIN32
    localtime_s(&local, &now);
#else
    localtime_r(&now, &local);
#endif
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &local);
    return run_cache_folder(location, data_folder, stamp, current_pid());
}

fs::path cache_environment_value()
{
#ifdef _WIN32
    const wchar_t* value = _wgetenv(L"HD_MAPPING_CACHE_DIR");
#else
    const char* value = std::getenv("HD_MAPPING_CACHE_DIR");
#endif
    return value && *value ? fs::path(value) : fs::path{};
}

const char* cache_source_label(CacheSource source)
{
    switch (source)
    {
    case CacheSource::Environment:
        return "HD_MAPPING_CACHE_DIR";
    case CacheSource::Session:
        return "chosen this session";
    case CacheSource::Default:
        break;
    }
    return "default";
}

std::string check_writable(const fs::path& folder)
{
    const fs::path probe = folder / (".hdmapping_write_test_" + std::to_string(current_pid()));
    const std::string data(4096, 'x');
    const auto os_error = []()
    {
        return errno ? std::generic_category().message(errno) : std::string("unknown error");
    };
    std::error_code ignored;
    errno = 0;
    {
        std::ofstream out(probe, std::ios::binary | std::ios::trunc);
        if (!out)
            return "cannot create a file (" + os_error() + ")";
        out.write(data.data(), static_cast<std::streamsize>(data.size()));
        out.close();
        if (!out)
        {
            const std::string why = "cannot write a file (" + os_error() + ")";
            fs::remove(probe, ignored);
            return why;
        }
    }
    std::error_code error;
    const auto size = fs::file_size(probe, error);
    if (error)
    {
        fs::remove(probe, ignored);
        return "cannot read the size of a written file (" + error.message() + ")";
    }
    if (size != data.size())
    {
        fs::remove(probe, ignored);
        return "a written file reads back as " + std::to_string(size) + " instead of " + std::to_string(data.size()) + " bytes";
    }
    if (!fs::remove(probe, error))
        return "cannot delete a written file (" + (error ? error.message() : std::string("it vanished")) + ")";
    return {};
}

void check_output_folders(const fs::path& data_folder, const std::optional<CacheChoice>& session)
{
    if (const std::string why = check_writable(data_folder); !why.empty())
        throw NotWritableError(
            "Cannot write to the data folder '" + data_folder.string() + "': " + why +
            ". Results are saved next to the data: copy the folder to a writable local disk and try again.");
    const CacheLocation cache = current_cache_location(data_folder, session);
    if (cache.kind == CacheKind::DataFolder)
        return;
    if (cache.base.empty())
        throw NotWritableError("The system temporary folder is unknown: choose another cache location.");
    const std::string where = "the cache location '" + cache.base.string() + "' (" + cache_source_label(cache.source) + ")";
    std::error_code error;
    fs::create_directories(cache.base, error);
    if (error)
        throw NotWritableError("Cannot create " + where + ": " + error.message());
    if (const std::string why = check_writable(cache.base); !why.empty())
        throw NotWritableError("Cannot write to " + where + ": " + why + ".");
}
