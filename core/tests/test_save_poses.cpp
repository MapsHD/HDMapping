#include <doctest.h>

#include <Core/point_clouds.h>

#if defined(__linux__) || defined(__APPLE__)
#include <csignal>
#include <filesystem>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

TEST_CASE("save_poses reports a write failure after opening the file")
{
    namespace fs = std::filesystem;
    const auto dir = fs::temp_directory_path() / ("hdmapping-poses-" + std::to_string(getpid()));
    REQUIRE(fs::create_directory(dir));
    const auto file = dir / "poses.mrp";
    PointClouds scans;
    scans.point_clouds.resize(1);
    scans.point_clouds.front().file_name = "scan.laz";

    // Keep the file size limit and signal disposition local to the child. Only the "1\n" header fits.
    const auto child = fork();
    if (child == 0)
    {
        const rlimit limit{ 2, 2 };
        if (std::signal(SIGXFSZ, SIG_IGN) == SIG_ERR || setrlimit(RLIMIT_FSIZE, &limit) != 0)
            _exit(2);
        _exit(scans.save_poses(file.string(), false) ? 1 : 0);
    }

    REQUIRE(child > 0);
    int status = 0;
    REQUIRE(waitpid(child, &status, 0) == child);
    REQUIRE(WIFEXITED(status));
    CHECK(fs::file_size(file) == 2);
    const int exit_code = WEXITSTATUS(status);
    CHECK_MESSAGE(exit_code == 0, "save_poses should return false on a short write");
    CHECK(fs::remove(file));
    CHECK(fs::remove(dir));
}
#endif
