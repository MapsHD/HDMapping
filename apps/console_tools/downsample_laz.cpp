// downsample_laz: voxel-grid downsampling of a point cloud (.laz/.las) or of every point cloud of a session
// (.mjs/.json).
//
// The first point that falls into each voxel is kept, unchanged and in the input order, with all its LAS
// attributes (intensity, gps time, colour, classification, point source id, extra bytes); the header and its
// VLRs are carried over. A session is written to a new folder: its point clouds downsampled, the files it
// refers to and the other small files next to it copied, so the folder opens in steps 2 and 3 like the original.
#include <HDMapping/ConsoleProgress.h>
#include <HDMapping/SessionPaths.h>

#include <laszip/laszip_api.h>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <unordered_set>

namespace fs = std::filesystem;

namespace
{
    using VoxelKey = std::array<int64_t, 3>;

    struct VoxelKeyHash
    {
        size_t operator()(const VoxelKey& k) const
        {
            uint64_t h = 0xcbf29ce484222325ULL;
            for (const int64_t v : k)
            {
                h ^= static_cast<uint64_t>(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
                h *= 0xff51afd7ed558ccdULL;
                h ^= h >> 33;
            }
            return static_cast<size_t>(h);
        }
    };

    struct Counts
    {
        uint64_t read = 0;
        uint64_t written = 0;
    };

    void print_usage(const char* app)
    {
        std::cout << "USAGE: " << app << " input output voxel_size_m\n"
                  << "  Keeps the first point of every voxel_size_m cube; kept points are not modified.\n"
                  << "  input   point cloud (.laz/.las) or session (.mjs/.json)\n"
                  << "  output  point cloud file for a point cloud input, a new folder for a session.\n"
                  << "          A session's point clouds are downsampled one by one, each in its own frame;\n"
                  << "          the session file, poses, trajectories and other files of its folder are copied.\n";
    }

    bool is_point_cloud(const fs::path& path)
    {
        std::string ext = path.extension().string();
        for (char& c : ext)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        return ext == ".laz" || ext == ".las";
    }

    bool same_file(const fs::path& a, const fs::path& b)
    {
        std::error_code ec;
        return fs::exists(b, ec) && fs::equivalent(a, b, ec);
    }

    //! Closes and destroys a laszip reader or writer when it goes out of scope.
    struct LaszipHandle
    {
        laszip_POINTER ptr = nullptr;
        bool is_writer = false;
        bool is_open = false;

        ~LaszipHandle()
        {
            if (!ptr)
                return;
            if (is_open)
                is_writer ? laszip_close_writer(ptr) : laszip_close_reader(ptr);
            laszip_destroy(ptr);
        }
    };

    std::string laszip_error(laszip_POINTER ptr)
    {
        laszip_CHAR* message = nullptr;
        if (!ptr || laszip_get_error(ptr, &message) || !message)
            return "unknown laszip error";
        return message;
    }

    //! Writes the first point of every voxel of `input` to `output`; the output is compressed if it is named *.laz.
    bool downsample_point_cloud(const fs::path& input, const fs::path& output, double voxel_size, Counts& counts)
    {
        LaszipHandle reader;
        LaszipHandle writer;
        writer.is_writer = true;
        if (laszip_create(&reader.ptr) || laszip_create(&writer.ptr))
        {
            spdlog::error("Cannot create the laszip reader and writer");
            return false;
        }

        laszip_BOOL is_compressed = 0;
        if (laszip_open_reader(reader.ptr, input.string().c_str(), &is_compressed))
        {
            spdlog::error("Cannot read '{}': {}", input.string(), laszip_error(reader.ptr));
            return false;
        }
        reader.is_open = true;

        laszip_header* header = nullptr;
        laszip_point* point = nullptr;
        if (laszip_get_header_pointer(reader.ptr, &header) || laszip_get_point_pointer(reader.ptr, &point))
        {
            spdlog::error("Cannot read the header of '{}': {}", input.string(), laszip_error(reader.ptr));
            return false;
        }
        const uint64_t total = header->number_of_point_records ? header->number_of_point_records : header->extended_number_of_point_records;

        if (laszip_set_header(writer.ptr, header))
        {
            spdlog::error("Cannot set the header of '{}': {}", output.string(), laszip_error(writer.ptr));
            return false;
        }
        std::string output_ext = output.extension().string();
        for (char& c : output_ext)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (laszip_open_writer(writer.ptr, output.string().c_str(), output_ext == ".laz"))
        {
            spdlog::error("Cannot write '{}': {}", output.string(), laszip_error(writer.ptr));
            return false;
        }
        writer.is_open = true;

        std::unordered_set<VoxelKey, VoxelKeyHash> occupied;
        ConsoleProgress progress(input.filename().string(), total);
        uint64_t written = 0;
        for (uint64_t i = 0; i < total; ++i)
        {
            if (laszip_read_point(reader.ptr))
            {
                spdlog::error("Cannot read point {} of '{}': {}", i, input.string(), laszip_error(reader.ptr));
                return false;
            }
            const VoxelKey key{
                static_cast<int64_t>(std::floor((header->x_offset + header->x_scale_factor * point->X) / voxel_size)),
                static_cast<int64_t>(std::floor((header->y_offset + header->y_scale_factor * point->Y) / voxel_size)),
                static_cast<int64_t>(std::floor((header->z_offset + header->z_scale_factor * point->Z) / voxel_size)),
            };
            if (occupied.insert(key).second)
            {
                if (laszip_set_point(writer.ptr, point) || laszip_write_point(writer.ptr) || laszip_update_inventory(writer.ptr))
                {
                    spdlog::error("Cannot write point {} to '{}': {}", i, output.string(), laszip_error(writer.ptr));
                    return false;
                }
                ++written;
            }
            progress.update(i + 1);
        }

        writer.is_open = false;
        if (laszip_close_writer(writer.ptr))
        {
            spdlog::error("Cannot finish '{}': {}", output.string(), laszip_error(writer.ptr));
            return false;
        }
        spdlog::info("{}: {} -> {} points ({:.1f}%)", input.filename().string(), total, written, total ? 100.0 * written / total : 0.0);
        counts.read += total;
        counts.written += written;
        return true;
    }

    //! Copies `from` into `out_dir` under its own name, unless it is missing or a file of that name is already there.
    bool copy_into(const fs::path& from, const fs::path& out_dir)
    {
        std::error_code ec;
        if (from.empty() || !fs::is_regular_file(from, ec) || fs::exists(out_dir / from.filename(), ec))
            return true;
        fs::copy_file(from, out_dir / from.filename(), ec);
        if (ec)
            spdlog::error("Cannot copy '{}' to '{}': {}", from.string(), out_dir.string(), ec.message());
        return !ec;
    }

    //! Trajectory file of a session point cloud: trajectory_lio_<N>.csv next to scan_lio_<N>.laz.
    fs::path trajectory_of(const fs::path& point_cloud)
    {
        const std::string stem = point_cloud.stem().string();
        return point_cloud.parent_path() / ("trajectory_lio_" + stem.substr(stem.find_last_of('_') + 1) + ".csv");
    }

    bool downsample_session(const fs::path& session_file, const fs::path& out_dir, double voxel_size)
    {
        nlohmann::json session;
        try
        {
            std::ifstream in(session_file);
            session = nlohmann::json::parse(in);
        } catch (const std::exception& e)
        {
            spdlog::error("Cannot read session '{}': {}", session_file.string(), e.what());
            return false;
        }
        if (!session.contains("laz_file_names") || !session["laz_file_names"].is_array())
        {
            spdlog::error("'{}' is not a session: it has no laz_file_names", session_file.string());
            return false;
        }

        std::error_code ec;
        const fs::path session_dir = fs::absolute(session_file, ec).parent_path();
        fs::create_directories(out_dir, ec);
        if (ec)
        {
            spdlog::error("Cannot create '{}': {}", out_dir.string(), ec.message());
            return false;
        }
        if (fs::equivalent(session_dir, out_dir, ec))
        {
            spdlog::error("The output folder is the session's own folder; choose another one");
            return false;
        }

        // The output folder is flat, so every file the session refers to is stored by its name alone.
        std::set<std::string> names;
        Counts counts;
        const size_t cloud_count = session["laz_file_names"].size();
        size_t cloud_index = 0;
        for (auto& entry : session["laz_file_names"])
        {
            const fs::path input = resolveSessionPath(entry.value("file_name", ""), session_file.string());
            const std::string name = input.filename().string();
            if (!names.insert(name).second)
            {
                spdlog::error("The session has two point clouds named '{}'; they would overwrite each other", name);
                return false;
            }
            spdlog::info("[{}/{}] {}", ++cloud_index, cloud_count, name);
            if (!downsample_point_cloud(input, out_dir / name, voxel_size, counts) || !copy_into(trajectory_of(input), out_dir))
                return false;
            entry["file_name"] = name;
        }

        auto& settings = session["Session Settings"];
        for (const char* key : { "poses_file_name", "initial_poses_file_name", "out_poses_file_name", "point_sizes_path" })
        {
            if (!settings.contains(key) || !settings[key].is_string() || settings[key].get<std::string>().empty())
                continue;
            const fs::path file = resolveSessionPath(settings[key].get<std::string>(), session_file.string());
            if (!copy_into(file, out_dir))
                return false;
            settings[key] = file.filename().string();
        }
        for (const char* key : { "folder_name", "out_folder_name" })
        {
            if (settings.contains(key))
                settings[key] = ".";
        }

        // Parameters, results and the like; point clouds that are not part of the session (exports) stay behind.
        for (const auto& item : fs::directory_iterator(session_dir, ec))
        {
            const bool is_session_file = fs::equivalent(item.path(), session_file, ec);
            if (!is_session_file && !is_point_cloud(item.path()) && !copy_into(item.path(), out_dir))
                return false;
        }

        const fs::path out_session = out_dir / session_file.filename();
        std::ofstream out(out_session);
        out << session.dump(2);
        out.close();
        if (!out)
        {
            spdlog::error("Cannot write '{}'", out_session.string());
            return false;
        }
        spdlog::info(
            "{} point clouds, {} -> {} points ({:.1f}%), session written to '{}'",
            cloud_count,
            counts.read,
            counts.written,
            counts.read ? 100.0 * counts.written / counts.read : 0.0,
            out_session.string());
        return true;
    }
} // namespace

int main(int argc, char* argv[])
{
    if (argc != 4)
    {
        print_usage(argv[0]);
        return 1;
    }
    const fs::path input = argv[1];
    const fs::path output = argv[2];
    char* end = nullptr;
    const double voxel_size = std::strtod(argv[3], &end);
    if (end == argv[3] || *end != '\0' || !(voxel_size > 0.0) || !std::isfinite(voxel_size))
    {
        spdlog::error("voxel_size_m must be a positive number of metres, got '{}'", argv[3]);
        return 1;
    }
    std::error_code ec;
    if (!fs::is_regular_file(input, ec))
    {
        spdlog::error("Input '{}' is not a file", input.string());
        return 2;
    }

    if (!is_point_cloud(input))
        return downsample_session(input, output, voxel_size) ? 0 : 3;

    if (!is_point_cloud(output))
    {
        spdlog::error("Output '{}' must be a .laz or .las file", output.string());
        return 1;
    }
    if (same_file(input, output))
    {
        spdlog::error("The output is the input file; choose another name");
        return 1;
    }
    if (output.has_parent_path())
        fs::create_directories(output.parent_path(), ec);
    Counts counts;
    return downsample_point_cloud(input, output, voxel_size, counts) ? 0 : 3;
}
