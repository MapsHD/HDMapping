#include <laszip/laszip_api.h>

#include <cassert>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <vector>

#include <spdlog/spdlog.h>

#include <HDMapping/ConsoleProgress.h>

struct Point
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float intensity = 0.0f;
    double timestamp = 0.0;
};

static_assert(sizeof(Point) == 24, "Invalid Point struct size!");

bool check_path_ext(const char* path, const char* ext)
{
    return std::filesystem::path(path).extension() == ext;
}

bool convert_and_save(const char* from, const char* to)
{
    laszip_POINTER laszip_reader = nullptr;
    if (laszip_create(&laszip_reader))
    {
        return false;
    }

    laszip_BOOL is_compressed = 0;
    if (laszip_open_reader(laszip_reader, from, &is_compressed))
    {
        return false;
    }

    laszip_header* header = nullptr;
    if (laszip_get_header_pointer(laszip_reader, &header))
    {
        return false;
    }

    laszip_point* point = nullptr;
    if (laszip_get_point_pointer(laszip_reader, &point))
    {
        return false;
    }

    laszip_I64 point_count = header->number_of_point_records ? header->number_of_point_records : header->extended_number_of_point_records;

    std::vector<Point> points(point_count);

    ConsoleProgress progress("Reading points", static_cast<uint64_t>(point_count));
    laszip_I64 point_read_count = 0;
    while (point_read_count < point_count)
    {
        if (laszip_read_point(laszip_reader))
        {
            return false;
        }

        points[point_read_count].x = header->x_offset + header->x_scale_factor * static_cast<double>(point->X);
        points[point_read_count].y = header->y_offset + header->y_scale_factor * static_cast<double>(point->Y);
        points[point_read_count].z = header->z_offset + header->z_scale_factor * static_cast<double>(point->Z);
        points[point_read_count].intensity = static_cast<double>(point->intensity);
        points[point_read_count].timestamp = static_cast<double>(point->gps_time);

        point_read_count++;
        progress.update(static_cast<uint64_t>(point_read_count));
    }
    progress.finish(static_cast<uint64_t>(point_read_count));

    if (laszip_close_reader(laszip_reader) || laszip_destroy(laszip_reader))
    {
        spdlog::error("Failed closing LASzip reader");
        return false;
    }

    if (std::ofstream to_file = std::ofstream(to, std::ios::out))
    {
        // The default 6 significant digits would print every timestamp as e.g. 1.731e+09.
        const auto coordinate_precision = to_file.precision();
        const auto timestamp_precision = std::numeric_limits<double>::max_digits10;

        ConsoleProgress write_progress("Writing points", points.size());
        uint64_t points_written = 0;
        for (const auto& point : points)
        {
            to_file << std::setprecision(coordinate_precision) << point.x << ' ' << point.y << ' ' << point.z << ' ' << point.intensity
                    << ' ' << std::setprecision(timestamp_precision) << point.timestamp << '\n';
            write_progress.update(++points_written);
        }
        write_progress.finish(points_written);

        to_file.close();
        if (!to_file)
        {
            spdlog::error("Failed writing TXT output {}", to);
            return false;
        }
    }
    else
    {
        return false;
    }

    return true;
}

int main(const int argc, const char** argv)
{
    const int expected_argc = 3;

    const char* expected_laz_extension = ".laz";
    const char* expected_ply_extension = ".txt";

    if (argc != expected_argc)
    {
        spdlog::error("Invalid argument count. Got {} expected {}", argc, expected_argc);
        spdlog::error("Usage : {} </PATH/FROM/POINT/CLOUD.laz> </PATH/TO/POINT/CLOUD.txt>", argv[0]);

        return EXIT_FAILURE;
    }

    const char* from = argv[1];
    const char* to = argv[2];

    if (!check_path_ext(from, expected_laz_extension))
    {
        spdlog::error("Invalid extension for input file {} - expected {}", from, expected_laz_extension);

        return EXIT_FAILURE;
    }

    if (!check_path_ext(to, expected_ply_extension))
    {
        spdlog::error("Invalid extension for output file {} - expected {}", from, expected_ply_extension);

        return EXIT_FAILURE;
    }

    if (!std::filesystem::exists(from))
    {
        spdlog::error("Input file {} - does not exist", from);

        return EXIT_FAILURE;
    }

    if (!convert_and_save(from, to))
    {
        spdlog::error("Conversion from {} to {} failed", from, to);

        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}