#include <doctest.h>

#include "../output_folders.h"

#include <chrono>

namespace fs = std::filesystem;

namespace
{
    // An empty folder under the system temporary folder, removed with everything in it when the test ends
    struct ScratchFolder
    {
        fs::path path;
        ScratchFolder()
        {
            const auto tick = std::chrono::steady_clock::now().time_since_epoch().count();
            path = fs::temp_directory_path() / ("hdmapping_test_output_folders_" + std::to_string(tick));
            fs::create_directories(path);
        }
        ~ScratchFolder()
        {
            std::error_code ignored;
            fs::remove_all(path, ignored);
        }
    };
} // namespace

TEST_CASE("resolve_cache_location: nothing set keeps the cache next to the data")
{
    const auto location = resolve_cache_location("/data/rec", std::nullopt, {}, "/tmp");
    CHECK(location.kind == CacheKind::DataFolder);
    CHECK(location.source == CacheSource::Default);
    CHECK(location.base == fs::path("/data/rec"));
}

TEST_CASE("resolve_cache_location: HD_MAPPING_CACHE_DIR names a custom location")
{
    const auto location = resolve_cache_location("/data/rec", std::nullopt, "/fast/cache", "/tmp");
    CHECK(location.kind == CacheKind::Custom);
    CHECK(location.source == CacheSource::Environment);
    CHECK(location.base == fs::path("/fast/cache"));
}

TEST_CASE("resolve_cache_location: a session pick overrides HD_MAPPING_CACHE_DIR")
{
    const auto data = resolve_cache_location("/data/rec", CacheChoice{ CacheKind::DataFolder, {} }, "/fast/cache", "/tmp");
    CHECK(data.kind == CacheKind::DataFolder);
    CHECK(data.source == CacheSource::Session);
    CHECK(data.base == fs::path("/data/rec"));

    const auto temp = resolve_cache_location("/data/rec", CacheChoice{ CacheKind::SystemTemp, {} }, "/fast/cache", "/tmp");
    CHECK(temp.kind == CacheKind::SystemTemp);
    CHECK(temp.base == fs::path("/tmp"));

    const auto custom = resolve_cache_location("/data/rec", CacheChoice{ CacheKind::Custom, "/other" }, "/fast/cache", "/tmp");
    CHECK(custom.kind == CacheKind::Custom);
    CHECK(custom.source == CacheSource::Session);
    CHECK(custom.base == fs::path("/other"));
}

TEST_CASE("run_cache_folder: one folder per run, named after the recording outside the data folder")
{
    const CacheLocation next_to_data{ "/data/rec", CacheKind::DataFolder, CacheSource::Default };
    CHECK(run_cache_folder(next_to_data, "/data/rec", "20261201-120000", 42) == fs::path("/data/rec/cache_20261201-120000_42"));

    const CacheLocation elsewhere{ "/fast/cache", CacheKind::Custom, CacheSource::Environment };
    CHECK(run_cache_folder(elsewhere, "/data/rec", "20261201-120000", 42) == fs::path("/fast/cache/rec_cache_20261201-120000_42"));
    CHECK(run_cache_folder(elsewhere, "/data/rec/", "20261201-120000", 42) == fs::path("/fast/cache/rec_cache_20261201-120000_42"));
}

TEST_CASE("check_writable: a writable folder passes and keeps no test file")
{
    ScratchFolder scratch;
    CHECK(check_writable(scratch.path).empty());
    CHECK(fs::is_empty(scratch.path));
}

TEST_CASE("check_writable: a missing folder fails")
{
    ScratchFolder scratch;
    CHECK_FALSE(check_writable(scratch.path / "missing").empty());
}

TEST_CASE("check_output_folders: a missing data folder throws NotWritableError")
{
    ScratchFolder scratch;
    CHECK_THROWS_AS(check_output_folders(scratch.path / "missing", CacheChoice{ CacheKind::DataFolder, {} }), NotWritableError);
}

TEST_CASE("check_output_folders: a missing cache location is created")
{
    ScratchFolder scratch;
    const fs::path cache = scratch.path / "cache" / "location";
    CHECK_NOTHROW(check_output_folders(scratch.path, CacheChoice{ CacheKind::Custom, cache }));
    CHECK(fs::is_directory(cache));
    CHECK(fs::is_empty(cache));
}
