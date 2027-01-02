#include "downsample_core.h"

#include <laszip/laszip_api.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#else
#include <cerrno>
#include <signal.h>
#include <unistd.h>
#endif

namespace fs = std::filesystem;

struct Record
{
    int32_t x = 0;
    int32_t y = 0;
    int32_t z = 0;
    uint16_t intensity = 0;
    uint8_t return_number = 0;
    uint8_t number_of_returns = 0;
    uint8_t classification = 0;
    uint8_t flags = 0;
    uint8_t scanner_channel = 0;
    uint8_t user_data = 0;
    int16_t scan_angle = 0;
    uint16_t point_source = 0;
    uint16_t rgb[3] = { 0, 0, 0 };
    uint16_t nir = 0;
    double gps_time = 0.0;
};

struct Key
{
    int64_t x = 0;
    int64_t y = 0;
    int64_t z = 0;

    bool operator<(const Key& other) const
    {
        if (x != other.x)
            return x < other.x;
        if (y != other.y)
            return y < other.y;
        return z < other.z;
    }

    bool operator==(const Key& other) const
    {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct Entry
{
    Key key;
    uint32_t index = 0;

    bool operator<(const Entry& other) const
    {
        if (key == other.key)
            return index < other.index;
        return key < other.key;
    }
};

struct Part
{
    fs::path file;
    uint64_t points = 0;
};

struct Downsample::Work
{
    fs::path folder;
    int extra_bytes = 0;
    std::vector<Key> part_lower;
    std::vector<Part> parts;
    std::vector<Record> memory_records;
    std::vector<uint8_t> memory_extra;

    ~Work()
    {
        if (folder.empty())
            return;
        std::error_code ec;
        fs::remove_all(folder, ec);
    }
};

static constexpr const char* kWorkPrefix = "downsample_work_";
static constexpr uint64_t kCancelCheck = 1 << 16;
static constexpr size_t kFilesPerRound = 64;
static constexpr size_t kFileBuffer = 1 << 20;
static constexpr double kMaxIndex = 4611686018427387904.0;

static int base_record_length(int format)
{
    switch (format)
    {
    case 0:
        return 20;
    case 1:
        return 28;
    case 2:
        return 26;
    case 3:
        return 34;
    case 6:
        return 30;
    case 7:
        return 36;
    case 8:
        return 38;
    default:
        return -1;
    }
}

static uint64_t record_bytes(int extra_bytes)
{
    return sizeof(Record) + static_cast<uint64_t>(extra_bytes);
}

static uint64_t memory_bytes_per_point(int extra_bytes)
{
    return record_bytes(extra_bytes) + std::max(sizeof(Key), sizeof(Entry) + sizeof(uint32_t));
}

static double seconds_since(const std::chrono::steady_clock::time_point& start)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

static bool index_of(int32_t raw, double scale, double offset, double edge, int64_t& index)
{
    double value = static_cast<double>(raw) * scale;
    value = value + offset;
    const double q = std::floor(value / edge);
    if (!(std::fabs(q) < kMaxIndex))
        return false;
    index = static_cast<int64_t>(q);
    return true;
}

struct Grid
{
    double scale[3] = { 1.0, 1.0, 1.0 };
    double offset[3] = { 0.0, 0.0, 0.0 };
    double edge[3] = { 1.0, 1.0, 1.0 };

    bool key(const Record& r, Key& k) const
    {
        return index_of(r.x, scale[0], offset[0], edge[0], k.x) && index_of(r.y, scale[1], offset[1], edge[1], k.y) &&
            index_of(r.z, scale[2], offset[2], edge[2], k.z);
    }
};

static Grid make_grid(const Downsample::InputInfo& info, const Downsample::Params& params)
{
    Grid g;
    for (int i = 0; i < 3; i++)
    {
        g.scale[i] = info.scale[i];
        g.offset[i] = info.offset[i];
    }
    g.edge[0] = params.bucket_x;
    g.edge[1] = params.bucket_y;
    g.edge[2] = params.bucket_z;
    return g;
}

static void to_record(const laszip_point& p, bool extended, Record& r)
{
    r.x = p.X;
    r.y = p.Y;
    r.z = p.Z;
    r.intensity = p.intensity;
    r.user_data = p.user_data;
    r.point_source = p.point_source_ID;
    r.gps_time = p.gps_time;
    r.rgb[0] = p.rgb[0];
    r.rgb[1] = p.rgb[1];
    r.rgb[2] = p.rgb[2];
    r.nir = p.rgb[3];
    const uint8_t direction_edge = static_cast<uint8_t>(p.scan_direction_flag | (p.edge_of_flight_line << 1));
    if (extended)
    {
        r.return_number = p.extended_return_number;
        r.number_of_returns = p.extended_number_of_returns;
        r.classification = p.extended_classification;
        r.flags = static_cast<uint8_t>(direction_edge | ((p.extended_classification_flags & 0x0F) << 2));
        r.scanner_channel = p.extended_scanner_channel;
        r.scan_angle = p.extended_scan_angle;
    }
    else
    {
        r.return_number = p.return_number;
        r.number_of_returns = p.number_of_returns;
        r.classification = p.classification;
        r.flags = static_cast<uint8_t>(direction_edge | (p.synthetic_flag << 2) | (p.keypoint_flag << 3) | (p.withheld_flag << 4));
        r.scanner_channel = 0;
        r.scan_angle = p.scan_angle_rank; // NOLINT(bugprone-signed-char-misuse) LAS scan angles can be negative.
    }
}

static void from_record(const Record& r, bool extended, laszip_point& p)
{
    p.X = r.x;
    p.Y = r.y;
    p.Z = r.z;
    p.intensity = r.intensity;
    p.user_data = r.user_data;
    p.point_source_ID = r.point_source;
    p.gps_time = r.gps_time;
    p.rgb[0] = r.rgb[0];
    p.rgb[1] = r.rgb[1];
    p.rgb[2] = r.rgb[2];
    p.rgb[3] = r.nir;
    p.scan_direction_flag = r.flags & 1;
    p.edge_of_flight_line = (r.flags >> 1) & 1;
    p.synthetic_flag = (r.flags >> 2) & 1;
    p.keypoint_flag = (r.flags >> 3) & 1;
    p.withheld_flag = (r.flags >> 4) & 1;
    if (extended)
    {
        p.extended_point_type = 1;
        p.extended_return_number = r.return_number & 0x0F;
        p.extended_number_of_returns = r.number_of_returns & 0x0F;
        p.extended_classification = r.classification;
        p.extended_classification_flags = (r.flags >> 2) & 0x0F;
        p.extended_scanner_channel = r.scanner_channel & 0x03;
        p.extended_scan_angle = r.scan_angle;
        p.return_number = std::min<uint8_t>(r.return_number, 7);
        p.number_of_returns = std::min<uint8_t>(r.number_of_returns, 7);
        p.classification = 0;
        p.scan_angle_rank = 0;
    }
    else
    {
        p.return_number = r.return_number & 0x07;
        p.number_of_returns = r.number_of_returns & 0x07;
        p.classification = r.classification & 0x1F;
        p.scan_angle_rank = static_cast<laszip_I8>(r.scan_angle);
    }
}

struct Reader
{
    laszip_POINTER handle = nullptr;
    laszip_header* header = nullptr;
    laszip_point* point = nullptr;
    uint64_t count = 0;
    std::string error;

    bool open(const fs::path& path)
    {
        if (laszip_create(&handle))
        {
            error = "cannot create the LAS reader";
            return false;
        }
        laszip_BOOL compressed = 0;
        if (laszip_open_reader(handle, path.string().c_str(), &compressed))
        {
            laszip_CHAR* message = nullptr;
            laszip_get_error(handle, &message);
            error = "cannot open " + path.string() + (message ? std::string(": ") + message : std::string());
            return false;
        }
        if (laszip_get_header_pointer(handle, &header) || laszip_get_point_pointer(handle, &point))
        {
            error = "cannot read the header of " + path.string();
            return false;
        }
        count = header->number_of_point_records;
        if (header->version_minor >= 4 && header->extended_number_of_point_records > 0)
            count = header->extended_number_of_point_records;
        return true;
    }

    ~Reader()
    {
        if (!handle)
            return;
        laszip_close_reader(handle);
        laszip_destroy(handle);
    }
};

enum class Status
{
    Ok,
    Cancelled,
    Error
};

struct Pass
{
    Status status = Status::Ok;
    std::string error;
};

template<typename Visit>
static Pass read_all_points(
    const fs::path& path, int extra_bytes, Downsample::Progress& progress, int stage, double from, double to, Visit visit)
{
    Pass pass;
    Reader reader;
    if (!reader.open(path))
    {
        pass.status = Status::Error;
        pass.error = reader.error;
        return pass;
    }
    progress.stage = stage;
    const bool extended = reader.header->point_data_format >= 6;
    Record record;
    for (uint64_t i = 0; i < reader.count; i++)
    {
        if (i % kCancelCheck == 0)
        {
            if (progress.cancel)
            {
                pass.status = Status::Cancelled;
                return pass;
            }
            progress.fraction = from + (to - from) * static_cast<double>(i) / static_cast<double>(reader.count);
        }
        if (laszip_read_point(reader.handle))
        {
            pass.status = Status::Error;
            pass.error = "cannot read point " + std::to_string(i) + " of " + path.string();
            return pass;
        }
        to_record(*reader.point, extended, record);
        const uint8_t* extra = extra_bytes > 0 ? reader.point->extra_bytes : nullptr;
        if (!visit(i, record, extra, pass))
        {
            if (pass.status == Status::Ok)
                pass.status = Status::Error;
            return pass;
        }
    }
    progress.fraction = to;
    return pass;
}

static std::string coordinate_error(uint64_t index)
{
    return "point " + std::to_string(index) + " lies too far from the origin for this bucket size";
}

Downsample::InputInfo Downsample::read_input_info(const fs::path& path)
{
    InputInfo info;
    Reader reader;
    if (!reader.open(path))
    {
        info.error = reader.error;
        return info;
    }
    const laszip_header& h = *reader.header;
    info.points = reader.count;
    info.version_major = h.version_major;
    info.version_minor = h.version_minor;
    info.point_format = h.point_data_format;
    info.record_length = h.point_data_record_length;
    info.header_bytes = h.offset_to_point_data;
    info.scale[0] = h.x_scale_factor;
    info.scale[1] = h.y_scale_factor;
    info.scale[2] = h.z_scale_factor;
    info.offset[0] = h.x_offset;
    info.offset[1] = h.y_offset;
    info.offset[2] = h.z_offset;
    info.min[0] = h.min_x;
    info.min[1] = h.min_y;
    info.min[2] = h.min_z;
    info.max[0] = h.max_x;
    info.max[1] = h.max_y;
    info.max[2] = h.max_z;
    std::error_code ec;
    info.file_bytes = fs::file_size(path, ec);
    if (ec)
        info.file_bytes = 0;
    const int base_length = base_record_length(info.point_format);
    if (base_length < 0)
    {
        info.error = "point format " + std::to_string(info.point_format) +
            " is not supported (formats 0-3 and 6-8 are; waveform formats cannot be thinned)";
        return info;
    }
    if (info.record_length < base_length)
    {
        info.error = "point record length " + std::to_string(info.record_length) + " is shorter than point format " +
            std::to_string(info.point_format) + " requires";
        return info;
    }
    info.ok = true;
    return info;
}

uint64_t Downsample::work_bytes_needed(const InputInfo& info)
{
    return info.points * record_bytes(info.record_length - std::max(0, base_record_length(info.point_format)));
}

uint64_t Downsample::available_disk_bytes(const fs::path& folder)
{
    if (folder.empty())
        return 0;
    std::error_code ec;
    const fs::space_info space = fs::space(folder, ec);
    return ec ? 0 : space.available;
}

static bool process_running(uint64_t pid)
{
#ifdef _WIN32
    HANDLE process = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, static_cast<DWORD>(pid));
    if (!process)
        return GetLastError() == ERROR_ACCESS_DENIED;
    DWORD code = 0;
    const bool running = GetExitCodeProcess(process, &code) && code == STILL_ACTIVE;
    CloseHandle(process);
    return running;
#else
    return kill(static_cast<pid_t>(pid), 0) == 0 || errno == EPERM;
#endif
}

static uint64_t own_pid()
{
#ifdef _WIN32
    return GetCurrentProcessId();
#else
    return static_cast<uint64_t>(getpid());
#endif
}

static void remove_leftovers(const fs::path& folder)
{
    std::error_code ec;
    if (!fs::is_directory(folder, ec))
        return;
    const std::string prefix(kWorkPrefix);
    for (fs::directory_iterator it(folder, ec), end; !ec && it != end; it.increment(ec))
    {
        const std::string name = it->path().filename().string();
        if (name.rfind(prefix, 0) != 0 || !it->is_directory(ec))
            continue;
        const std::string rest = name.substr(prefix.size());
        const size_t cut = rest.find('_');
        uint64_t pid = 0;
        try
        {
            pid = std::stoull(rest.substr(0, cut));
        } catch (const std::exception&)
        {
            continue;
        }
        if (pid == own_pid() || process_running(pid))
            continue;
        std::error_code remove_ec;
        fs::remove_all(it->path(), remove_ec);
    }
}

static fs::path new_work_folder(const fs::path& parent)
{
    static std::atomic<uint64_t> counter{ 0 };
    return parent / (std::string(kWorkPrefix) + std::to_string(own_pid()) + "_" + std::to_string(counter++));
}

static uint64_t points_in_memory(const Downsample::Params& params, int extra_bytes)
{
    uint64_t capacity = Downsample::memory_budget_bytes(params) / memory_bytes_per_point(extra_bytes);
    if (params.max_points_in_memory > 0)
        capacity = std::min(capacity, params.max_points_in_memory);
    capacity = std::min<uint64_t>(capacity, std::numeric_limits<uint32_t>::max());
    return std::max<uint64_t>(capacity, 1);
}

struct Unit
{
    Key lower;
    uint64_t points = 0;
};

static Pass plan_parts(
    const Downsample::Params& params,
    const Grid& grid,
    int extra_bytes,
    uint64_t capacity,
    Downsample::Progress& progress,
    std::vector<Unit>& units)
{
    std::unordered_map<int64_t, uint64_t> slabs;
    Pass pass = read_all_points(
        params.input,
        extra_bytes,
        progress,
        Downsample::StageCountSlabs,
        0.0,
        1.0,
        [&](uint64_t i, const Record& r, const uint8_t*, Pass& p)
        {
            Key k;
            if (!grid.key(r, k))
            {
                p.error = coordinate_error(i);
                return false;
            }
            slabs[k.x]++;
            return true;
        });
    if (pass.status != Status::Ok)
        return pass;

    std::vector<std::pair<int64_t, uint64_t>> slab_list(slabs.begin(), slabs.end());
    std::sort(slab_list.begin(), slab_list.end());
    std::unordered_set<int64_t> big_slabs;
    for (const auto& [x, n] : slab_list)
        if (n > capacity)
            big_slabs.insert(x);

    std::map<std::pair<int64_t, int64_t>, uint64_t> columns;
    std::map<Key, uint64_t> buckets;
    if (!big_slabs.empty())
    {
        pass = read_all_points(
            params.input,
            extra_bytes,
            progress,
            Downsample::StageRefineSlabs,
            0.0,
            0.5,
            [&](uint64_t, const Record& r, const uint8_t*, Pass&)
            {
                Key k;
                grid.key(r, k);
                if (big_slabs.count(k.x))
                    columns[{ k.x, k.y }]++;
                return true;
            });
        if (pass.status != Status::Ok)
            return pass;
        std::map<int64_t, std::unordered_set<int64_t>> big_columns;
        for (const auto& [xy, n] : columns)
            if (n > capacity)
                big_columns[xy.first].insert(xy.second);
        if (!big_columns.empty())
        {
            pass = read_all_points(
                params.input,
                extra_bytes,
                progress,
                Downsample::StageRefineSlabs,
                0.5,
                1.0,
                [&](uint64_t, const Record& r, const uint8_t*, Pass&)
                {
                    Key k;
                    grid.key(r, k);
                    const auto it = big_columns.find(k.x);
                    if (it != big_columns.end() && it->second.count(k.y))
                        buckets[k]++;
                    return true;
                });
            if (pass.status != Status::Ok)
                return pass;
            for (const auto& [k, n] : buckets)
                if (n > capacity)
                {
                    pass.status = Status::Error;
                    pass.error = "one bucket holds " + std::to_string(n) + " points, more than the memory limit allows (" +
                        std::to_string(capacity) + "); raise the memory limit or use a smaller bucket";
                    return pass;
                }
        }
    }

    const int64_t lowest = std::numeric_limits<int64_t>::min();
    auto column_it = columns.begin();
    auto bucket_it = buckets.begin();
    for (const auto& [x, n] : slab_list)
    {
        if (!big_slabs.count(x))
        {
            units.push_back({ Key{ x, lowest, lowest }, n });
            continue;
        }
        while (column_it != columns.end() && column_it->first.first < x)
            ++column_it;
        for (; column_it != columns.end() && column_it->first.first == x; ++column_it)
        {
            const int64_t y = column_it->first.second;
            if (column_it->second <= capacity)
            {
                units.push_back({ Key{ x, y, lowest }, column_it->second });
                continue;
            }
            while (bucket_it != buckets.end() && (bucket_it->first.x < x || (bucket_it->first.x == x && bucket_it->first.y < y)))
                ++bucket_it;
            for (; bucket_it != buckets.end() && bucket_it->first.x == x && bucket_it->first.y == y; ++bucket_it)
                units.push_back({ bucket_it->first, bucket_it->second });
        }
    }
    return pass;
}

static size_t part_of(const std::vector<Key>& lower, const Key& k)
{
    return static_cast<size_t>(std::upper_bound(lower.begin(), lower.end(), k) - lower.begin()) - 1;
}

struct PartWriter
{
    std::FILE* file = nullptr;
    std::vector<char> buffer;

    ~PartWriter()
    {
        if (file)
            std::fclose(file);
    }
};

static std::FILE* open_file(const fs::path& path, const char* mode)
{
#ifdef _WIN32
    const std::wstring wide_mode(mode, mode + std::strlen(mode));
    return _wfopen(path.wstring().c_str(), wide_mode.c_str());
#else
    return std::fopen(path.string().c_str(), mode);
#endif
}

static Pass split_into_parts(const Downsample::Params& params, const Grid& grid, Downsample::Work& work, Downsample::Progress& progress)
{
    Pass pass;
    const size_t rounds = (work.parts.size() + kFilesPerRound - 1) / kFilesPerRound;
    for (size_t round = 0; round < rounds; round++)
    {
        const size_t first = round * kFilesPerRound;
        const size_t last = std::min(work.parts.size(), first + kFilesPerRound);
        std::vector<PartWriter> writers(last - first);
        for (size_t i = first; i < last; i++)
        {
            PartWriter& w = writers[i - first];
            w.file = open_file(work.parts[i].file, "wb");
            if (!w.file)
            {
                pass.status = Status::Error;
                pass.error = "cannot create work file " + work.parts[i].file.string();
                return pass;
            }
            w.buffer.resize(kFileBuffer);
            std::setvbuf(w.file, w.buffer.data(), _IOFBF, w.buffer.size());
        }
        pass = read_all_points(
            params.input,
            work.extra_bytes,
            progress,
            Downsample::StageSplit,
            static_cast<double>(round) / rounds,
            static_cast<double>(round + 1) / rounds,
            [&](uint64_t i, const Record& r, const uint8_t* extra, Pass& p)
            {
                Key k;
                if (!grid.key(r, k))
                {
                    p.error = coordinate_error(i);
                    return false;
                }
                const size_t part = part_of(work.part_lower, k);
                if (part < first || part >= last)
                    return true;
                std::FILE* f = writers[part - first].file;
                if (std::fwrite(&r, sizeof(Record), 1, f) != 1 ||
                    (work.extra_bytes > 0 && std::fwrite(extra, static_cast<size_t>(work.extra_bytes), 1, f) != 1))
                {
                    p.error = "cannot write work file " + work.parts[part].file.string() + " (disk full?)";
                    return false;
                }
                return true;
            });
        if (pass.status != Status::Ok)
            return pass;
        for (size_t i = first; i < last; i++)
        {
            PartWriter& w = writers[i - first];
            const bool closed = std::fclose(w.file) == 0;
            w.file = nullptr;
            if (!closed)
            {
                pass.status = Status::Error;
                pass.error = "cannot write work file " + work.parts[i].file.string() + " (disk full?)";
                return pass;
            }
        }
    }
    return pass;
}

static bool load_part(
    const Downsample::Work& work, size_t index, std::vector<Record>& records, std::vector<uint8_t>& extra, std::string& error)
{
    const Part& part = work.parts[index];
    records.resize(part.points);
    extra.resize(part.points * static_cast<uint64_t>(work.extra_bytes));
    std::FILE* f = open_file(part.file, "rb");
    if (!f)
    {
        error = "cannot open work file " + part.file.string();
        return false;
    }
    std::vector<char> buffer(kFileBuffer);
    std::setvbuf(f, buffer.data(), _IOFBF, buffer.size());
    bool ok = true;
    if (work.extra_bytes == 0)
        ok = std::fread(records.data(), sizeof(Record), records.size(), f) == records.size();
    for (uint64_t i = 0; work.extra_bytes > 0 && i < part.points && ok; i++)
    {
        ok = std::fread(&records[i], sizeof(Record), 1, f) == 1;
        if (ok && work.extra_bytes > 0)
            ok = std::fread(&extra[i * work.extra_bytes], static_cast<size_t>(work.extra_bytes), 1, f) == 1;
    }
    std::fclose(f);
    if (!ok)
        error = "work file " + part.file.string() + " is shorter than expected";
    return ok;
}

struct PartData
{
    const std::vector<Record>* records = nullptr;
    const std::vector<uint8_t>* extra = nullptr;
    std::vector<Record> loaded_records;
    std::vector<uint8_t> loaded_extra;
};

static void reserve_part_buffers(const Downsample::Work& work, uint64_t largest_part, PartData& data)
{
    if (work.parts.empty())
        return;
    data.loaded_records.reserve(largest_part);
    data.loaded_extra.reserve(largest_part * static_cast<uint64_t>(work.extra_bytes));
}

static bool part_data(const Downsample::Work& work, size_t index, PartData& data, std::string& error)
{
    if (work.parts.empty())
    {
        data.records = &work.memory_records;
        data.extra = &work.memory_extra;
        return true;
    }
    data.loaded_records.clear();
    data.loaded_extra.clear();
    if (!load_part(work, index, data.loaded_records, data.loaded_extra, error))
        return false;
    data.records = &data.loaded_records;
    data.extra = &data.loaded_extra;
    return true;
}

static void fill_counts(std::map<uint64_t, uint64_t>& histogram, Downsample::Base& base)
{
    base.buckets_by_count.assign(histogram.begin(), histogram.end());
    base.buckets = 0;
    base.points = 0;
    for (const auto& [count, buckets] : base.buckets_by_count)
    {
        base.buckets += buckets;
        base.points += count * buckets;
    }
    if (base.buckets == 0)
        return;
    base.min_count = base.buckets_by_count.front().first;
    base.max_count = base.buckets_by_count.back().first;
    const uint64_t rank_low = (base.buckets - 1) / 2;
    const uint64_t rank_high = base.buckets / 2;
    uint64_t seen = 0;
    bool low_found = false;
    for (const auto& [count, buckets] : base.buckets_by_count)
    {
        if (!low_found && rank_low < seen + buckets)
        {
            base.median_low = count;
            low_found = true;
        }
        if (rank_high < seen + buckets)
        {
            base.median_high = count;
            break;
        }
        seen += buckets;
    }
}

Downsample::Base Downsample::analyze(const Params& params, Progress& progress)
{
    const auto start = std::chrono::steady_clock::now();
    Base base;
    base.bucket[0] = params.bucket_x;
    base.bucket[1] = params.bucket_y;
    base.bucket[2] = params.bucket_z;
    const auto fail = [&](const Pass& pass)
    {
        base.cancelled = pass.status == Status::Cancelled;
        base.error = base.cancelled ? std::string("cancelled") : pass.error;
        base.work.reset();
        return base;
    };

    base.input = read_input_info(params.input);
    if (!base.input.ok)
        return fail({ Status::Error, base.input.error });
    const auto valid_edge = [](double edge)
    {
        return std::isfinite(edge) && edge > 0.0;
    };
    if (!valid_edge(params.bucket_x) || !valid_edge(params.bucket_y) || !valid_edge(params.bucket_z))
        return fail({ Status::Error, "bucket edges must be positive and finite" });

    auto work = std::make_shared<Work>();
    work->extra_bytes = base.input.record_length - base_record_length(base.input.point_format);
    const Grid grid = make_grid(base.input, params);
    const uint64_t capacity = points_in_memory(params, work->extra_bytes);
    const fs::path folder = work_folder(params);
    remove_leftovers(folder);

    if (base.input.points <= capacity)
    {
        work->memory_records.reserve(base.input.points);
        work->memory_extra.reserve(base.input.points * static_cast<uint64_t>(work->extra_bytes));
        const Pass pass = read_all_points(
            params.input,
            work->extra_bytes,
            progress,
            StageSplit,
            0.0,
            1.0,
            [&](uint64_t i, const Record& r, const uint8_t* extra, Pass& p)
            {
                Key k;
                if (!grid.key(r, k))
                {
                    p.error = coordinate_error(i);
                    return false;
                }
                work->memory_records.push_back(r);
                if (work->extra_bytes > 0)
                    work->memory_extra.insert(work->memory_extra.end(), extra, extra + work->extra_bytes);
                return true;
            });
        if (pass.status != Status::Ok)
            return fail(pass);
        base.largest_part = work->memory_records.size();
    }
    else
    {
        std::vector<Unit> units;
        Pass pass = plan_parts(params, grid, work->extra_bytes, capacity, progress, units);
        if (pass.status != Status::Ok)
            return fail(pass);
        uint64_t filled = 0;
        for (const Unit& unit : units)
        {
            if (work->parts.empty() || filled + unit.points > capacity)
            {
                work->part_lower.push_back(unit.lower);
                work->parts.push_back({});
                filled = 0;
            }
            work->parts.back().points += unit.points;
            filled += unit.points;
        }
        const uint64_t needed = work_bytes_needed(base.input);
        const uint64_t free_bytes = available_disk_bytes(folder);
        if (needed > free_bytes)
            return fail(
                { Status::Error,
                  "not enough free space for work files in " + folder.string() + ": " + std::to_string(needed / (1024 * 1024)) +
                      " MB needed, " + std::to_string(free_bytes / (1024 * 1024)) + " MB free; choose another work folder" });
        work->folder = new_work_folder(folder);
        std::error_code ec;
        fs::create_directories(work->folder, ec);
        if (ec)
        {
            const std::string message = "cannot create work folder " + work->folder.string() + ": " + ec.message();
            work->folder.clear();
            return fail({ Status::Error, message });
        }
        for (size_t i = 0; i < work->parts.size(); i++)
        {
            work->parts[i].file = work->folder / ("part_" + std::to_string(i) + ".bin");
            base.largest_part = std::max(base.largest_part, work->parts[i].points);
        }
        pass = split_into_parts(params, grid, *work, progress);
        if (pass.status != Status::Ok)
            return fail(pass);
        base.parts = work->parts.size();
        base.work_bytes = needed;
    }

    progress.stage = StageCountBuckets;
    progress.fraction = 0.0;
    std::map<uint64_t, uint64_t> histogram;
    const size_t part_count = std::max<size_t>(work->parts.size(), 1);
    PartData data;
    reserve_part_buffers(*work, base.largest_part, data);
    std::vector<Key> keys;
    keys.reserve(base.largest_part);
    for (size_t part = 0; part < part_count; part++)
    {
        if (progress.cancel)
            return fail({ Status::Cancelled, "" });
        std::string error;
        if (!part_data(*work, part, data, error))
            return fail({ Status::Error, error });
        const std::vector<Record>& records = *data.records;
        if (!work->parts.empty() && records.size() != work->parts[part].points)
            return fail({ Status::Error, "work file " + work->parts[part].file.string() + " has an unexpected size" });
        keys.resize(records.size());
        const auto report = [&](double fraction)
        {
            progress.fraction = (static_cast<double>(part) + fraction) / static_cast<double>(part_count);
        };
        for (size_t i = 0; i < records.size(); i++)
        {
            if (i % kCancelCheck == 0)
            {
                if (progress.cancel)
                    return fail({ Status::Cancelled, "" });
                report(0.25 * static_cast<double>(i) / static_cast<double>(records.size()));
            }
            grid.key(records[i], keys[i]);
        }
        report(0.25);
        std::sort(keys.begin(), keys.end());
        report(0.75);
        size_t next_report = 0;
        for (size_t i = 0; i < keys.size();)
        {
            if (i >= next_report)
            {
                if (progress.cancel)
                    return fail({ Status::Cancelled, "" });
                report(0.75 + 0.25 * static_cast<double>(i) / static_cast<double>(keys.size()));
                next_report = i + kCancelCheck;
            }
            size_t j = i + 1;
            while (j < keys.size() && keys[j] == keys[i])
                j++;
            histogram[j - i]++;
            i = j;
        }
        report(1.0);
    }
    fill_counts(histogram, base);
    if (base.points != base.input.points)
        return fail(
            { Status::Error, "counted " + std::to_string(base.points) + " points, the header says " + std::to_string(base.input.points) });
    base.work = work;
    base.ok = true;
    base.seconds = seconds_since(start);
    return base;
}

static int64_t divide_half_away(int64_t sum, uint64_t count)
{
    const uint64_t magnitude = sum < 0 ? static_cast<uint64_t>(-(sum + 1)) + 1 : static_cast<uint64_t>(sum);
    const uint64_t q = (2 * magnitude + count) / (2 * count);
    return sum < 0 ? -static_cast<int64_t>(q) : static_cast<int64_t>(q);
}

struct GroupMaker
{
    Downsample::Method method = Downsample::Method::Median;
    Downsample::EvenMedian even = Downsample::EvenMedian::MeanOfMiddle;
    double scale[3] = { 1.0, 1.0, 1.0 };
    std::vector<int64_t> values;
    std::vector<uint32_t> codes;

    int64_t median(const std::vector<Record>& records, const uint32_t* group, size_t m, int64_t (*get)(const Record&))
    {
        values.resize(m);
        for (size_t i = 0; i < m; i++)
            values[i] = get(records[group[i]]);
        const size_t mid = m / 2;
        std::nth_element(values.begin(), values.begin() + mid, values.end());
        const int64_t upper = values[mid];
        if (m % 2 == 1)
            return upper;
        const int64_t lower = *std::max_element(values.begin(), values.begin() + mid);
        if (even == Downsample::EvenMedian::Lower)
            return lower;
        return divide_half_away(lower + upper, 2);
    }

    double median_double(const std::vector<Record>& records, const uint32_t* group, size_t m, int64_t (*get)(const Record&))
    {
        values.resize(m);
        for (size_t i = 0; i < m; i++)
            values[i] = get(records[group[i]]);
        const size_t mid = m / 2;
        std::nth_element(values.begin(), values.begin() + mid, values.end());
        const int64_t upper = values[mid];
        if (m % 2 == 1)
            return static_cast<double>(upper);
        const int64_t lower = *std::max_element(values.begin(), values.begin() + mid);
        if (even == Downsample::EvenMedian::Lower)
            return static_cast<double>(lower);
        return static_cast<double>(lower + upper) / 2.0;
    }

    double median_time(const std::vector<Record>& records, const uint32_t* group, size_t m)
    {
        std::vector<double> times(m);
        for (size_t i = 0; i < m; i++)
            times[i] = records[group[i]].gps_time;
        const size_t mid = m / 2;
        std::nth_element(times.begin(), times.begin() + mid, times.end());
        const double upper = times[mid];
        if (m % 2 == 1)
            return upper;
        const double lower = *std::max_element(times.begin(), times.begin() + mid);
        if (even == Downsample::EvenMedian::Lower)
            return lower;
        return (lower + upper) / 2.0;
    }

    static int64_t mean(const std::vector<Record>& records, const uint32_t* group, size_t m, int64_t (*get)(const Record&))
    {
        int64_t sum = 0;
        for (size_t i = 0; i < m; i++)
            sum += get(records[group[i]]);
        return divide_half_away(sum, m);
    }

    static double mean_time(const std::vector<Record>& records, const uint32_t* group, size_t m)
    {
        double sum = 0.0;
        for (size_t i = 0; i < m; i++)
            sum = sum + records[group[i]].gps_time;
        return sum / static_cast<double>(m);
    }

    uint32_t mode(const std::vector<Record>& records, const uint32_t* group, size_t m, uint32_t (*get)(const Record&))
    {
        codes.resize(m);
        for (size_t i = 0; i < m; i++)
            codes[i] = get(records[group[i]]);
        std::sort(codes.begin(), codes.end());
        uint32_t best = codes[0];
        size_t best_run = 0;
        for (size_t i = 0; i < m;)
        {
            size_t j = i + 1;
            while (j < m && codes[j] == codes[i])
                j++;
            if (j - i > best_run)
            {
                best_run = j - i;
                best = codes[i];
            }
            i = j;
        }
        return best;
    }

    static uint8_t flags(const std::vector<Record>& records, const uint32_t* group, size_t m)
    {
        uint8_t result = 0;
        for (int bit = 0; bit < 6; bit++)
        {
            size_t ones = 0;
            for (size_t i = 0; i < m; i++)
                ones += (records[group[i]].flags >> bit) & 1;
            if (2 * ones > m)
                result = static_cast<uint8_t>(result | (1 << bit));
        }
        return result;
    }

    uint32_t nearest(const std::vector<Record>& records, const uint32_t* group, size_t m)
    {
        const double mx = median_double(
            records,
            group,
            m,
            [](const Record& r) -> int64_t
            {
                return r.x;
            });
        const double my = median_double(
            records,
            group,
            m,
            [](const Record& r) -> int64_t
            {
                return r.y;
            });
        const double mz = median_double(
            records,
            group,
            m,
            [](const Record& r) -> int64_t
            {
                return r.z;
            });
        uint32_t best = group[0];
        double best_distance = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < m; i++)
        {
            const Record& r = records[group[i]];
            double dx = static_cast<double>(r.x) - mx;
            dx = dx * scale[0];
            double dy = static_cast<double>(r.y) - my;
            dy = dy * scale[1];
            double dz = static_cast<double>(r.z) - mz;
            dz = dz * scale[2];
            double distance = dx * dx;
            distance = distance + dy * dy;
            distance = distance + dz * dz;
            if (distance < best_distance)
            {
                best_distance = distance;
                best = group[i];
            }
        }
        return best;
    }

    Record make(const std::vector<Record>& records, const uint32_t* group, size_t m)
    {
        Record out = records[group[0]];
        const bool use_mean = method == Downsample::Method::Mean;
        const auto value = [&](int64_t (*get)(const Record&))
        {
            return use_mean ? mean(records, group, m, get) : median(records, group, m, get);
        };
        out.x = static_cast<int32_t>(value(
            [](const Record& r) -> int64_t
            {
                return r.x;
            }));
        out.y = static_cast<int32_t>(value(
            [](const Record& r) -> int64_t
            {
                return r.y;
            }));
        out.z = static_cast<int32_t>(value(
            [](const Record& r) -> int64_t
            {
                return r.z;
            }));
        out.intensity = static_cast<uint16_t>(value(
            [](const Record& r) -> int64_t
            {
                return r.intensity;
            }));
        out.rgb[0] = static_cast<uint16_t>(value(
            [](const Record& r) -> int64_t
            {
                return r.rgb[0];
            }));
        out.rgb[1] = static_cast<uint16_t>(value(
            [](const Record& r) -> int64_t
            {
                return r.rgb[1];
            }));
        out.rgb[2] = static_cast<uint16_t>(value(
            [](const Record& r) -> int64_t
            {
                return r.rgb[2];
            }));
        out.nir = static_cast<uint16_t>(value(
            [](const Record& r) -> int64_t
            {
                return r.nir;
            }));
        out.scan_angle = static_cast<int16_t>(value(
            [](const Record& r) -> int64_t
            {
                return r.scan_angle;
            }));
        out.gps_time = use_mean ? mean_time(records, group, m) : median_time(records, group, m);
        out.classification = static_cast<uint8_t>(mode(
            records,
            group,
            m,
            [](const Record& r) -> uint32_t
            {
                return r.classification;
            }));
        const uint32_t returns = mode(
            records,
            group,
            m,
            [](const Record& r) -> uint32_t
            {
                return (static_cast<uint32_t>(r.return_number) << 8) | r.number_of_returns;
            });
        out.return_number = static_cast<uint8_t>(returns >> 8);
        out.number_of_returns = static_cast<uint8_t>(returns & 0xFF);
        out.flags = flags(records, group, m);
        out.scanner_channel = static_cast<uint8_t>(mode(
            records,
            group,
            m,
            [](const Record& r) -> uint32_t
            {
                return r.scanner_channel;
            }));
        out.user_data = static_cast<uint8_t>(mode(
            records,
            group,
            m,
            [](const Record& r) -> uint32_t
            {
                return r.user_data;
            }));
        out.point_source = static_cast<uint16_t>(mode(
            records,
            group,
            m,
            [](const Record& r) -> uint32_t
            {
                return r.point_source;
            }));
        return out;
    }
};

struct Writer
{
    laszip_POINTER handle = nullptr;
    laszip_point* point = nullptr;
    bool open = false;

    ~Writer()
    {
        if (!handle)
            return;
        if (open)
            laszip_close_writer(handle);
        laszip_destroy(handle);
    }
};

static std::string laszip_message(laszip_POINTER handle)
{
    laszip_CHAR* message = nullptr;
    laszip_get_error(handle, &message);
    return message ? std::string(message) : std::string("unknown LASzip error");
}

static bool is_laz(const fs::path& path)
{
    std::string ext = path.extension().string();
    std::transform(
        ext.begin(),
        ext.end(),
        ext.begin(),
        [](unsigned char c)
        {
            return static_cast<char>(std::tolower(c));
        });
    return ext == ".laz";
}

static bool open_writer(const Downsample::Params& params, const fs::path& path, Writer& writer, std::string& error)
{
    Reader reader;
    if (!reader.open(params.input))
    {
        error = reader.error;
        return false;
    }
    laszip_header header = *reader.header;
    const char software[] = "HDMapping downsample";
    std::memset(header.generating_software, 0, sizeof(header.generating_software));
    std::memcpy(header.generating_software, software, sizeof(software) - 1);
    header.number_of_point_records = 0;
    for (auto& n : header.number_of_points_by_return)
        n = 0;
    header.extended_number_of_point_records = 0;
    for (auto& n : header.extended_number_of_points_by_return)
        n = 0;
    header.start_of_waveform_data_packet_record = 0;
    header.start_of_first_extended_variable_length_record = 0;
    header.number_of_extended_variable_length_records = 0;
    header.min_x = header.max_x = header.min_y = header.max_y = header.min_z = header.max_z = 0.0;
    if (laszip_create(&writer.handle))
    {
        error = "cannot create the LAS writer";
        return false;
    }
    if (laszip_set_header(writer.handle, &header) || laszip_preserve_generating_software(writer.handle, 1))
    {
        error = "cannot set the output header: " + laszip_message(writer.handle);
        return false;
    }
    if (laszip_open_writer(writer.handle, path.string().c_str(), is_laz(params.output) ? 1 : 0))
    {
        error = "cannot create " + path.string() + ": " + laszip_message(writer.handle);
        return false;
    }
    writer.open = true;
    if (laszip_get_point_pointer(writer.handle, &writer.point))
    {
        error = "cannot get the output point";
        return false;
    }
    return true;
}

static bool write_points(
    const Downsample::Params& params,
    const Downsample::Base& base,
    Downsample::Progress& progress,
    const fs::path& temporary,
    uint64_t& written,
    std::string& error,
    bool& cancelled)
{
    const Downsample::Work& work = *base.work;
    const Grid grid = make_grid(base.input, params);
    const bool extended = base.input.point_format >= 6;
    const bool every_point = Downsample::keeps_every_point(params);
    const auto fail = [&](const std::string& message, bool cancel)
    {
        error = message;
        cancelled = cancel;
        return false;
    };
    {
        Writer writer;
        if (!open_writer(params, temporary, writer, error))
            return fail(error, false);

        progress.stage = Downsample::StageSave;
        progress.fraction = 0.0;
        GroupMaker maker;
        maker.method = params.method;
        maker.even = params.even_median;
        const uint64_t noise_max_count = Downsample::noise_max_count(params);
        for (int i = 0; i < 3; i++)
            maker.scale[i] = base.input.scale[i];

        const size_t part_count = std::max<size_t>(work.parts.size(), 1);
        PartData data;
        reserve_part_buffers(work, base.largest_part, data);
        std::vector<Entry> entries;
        std::vector<uint32_t> order;
        entries.reserve(base.largest_part);
        order.reserve(base.largest_part);
        for (size_t part = 0; part < part_count; part++)
        {
            if (!part_data(work, part, data, error))
                return fail(error, false);
            const std::vector<Record>& records = *data.records;
            const std::vector<uint8_t>& extra = *data.extra;
            entries.resize(records.size());
            const auto report = [&](double fraction)
            {
                progress.fraction = (static_cast<double>(part) + fraction) / static_cast<double>(part_count);
            };
            for (size_t i = 0; i < records.size(); i++)
            {
                if (i % kCancelCheck == 0)
                {
                    if (progress.cancel)
                        return fail("", true);
                    report(0.15 * static_cast<double>(i) / static_cast<double>(records.size()));
                }
                grid.key(records[i], entries[i].key);
                entries[i].index = static_cast<uint32_t>(i);
            }
            report(0.15);
            std::sort(entries.begin(), entries.end());
            order.resize(entries.size());
            for (size_t i = 0; i < entries.size(); i++)
                order[i] = entries[i].index;

            report(0.35);
            size_t next_report = 0;
            const auto report_processed = [&](size_t processed)
            {
                if (processed >= next_report)
                {
                    report(0.35 + 0.65 * static_cast<double>(processed) / static_cast<double>(entries.size()));
                    next_report = processed + kCancelCheck;
                }
            };
            for (size_t i = 0; i < entries.size();)
            {
                report_processed(i);
                size_t j = i + 1;
                while (j < entries.size() && entries[j].key == entries[i].key)
                    j++;
                const uint64_t n = j - i;
                const uint64_t k = n <= noise_max_count ? 0 : Downsample::points_kept(n, params);
                for (uint64_t g = 0; g < k; g++)
                {
                    const uint64_t from = n * g / k;
                    const uint64_t to = n * (g + 1) / k;
                    const uint32_t* group = order.data() + i + from;
                    const size_t m = static_cast<size_t>(to - from);
                    uint32_t source = group[0];
                    Record out;
                    if (every_point)
                        out = records[source];
                    else if (params.method == Downsample::Method::NearestToMedian)
                    {
                        source = maker.nearest(records, group, m);
                        out = records[source];
                    }
                    else
                        out = maker.make(records, group, m);
                    from_record(out, extended, *writer.point);
                    if (work.extra_bytes > 0)
                        std::memcpy(
                            writer.point->extra_bytes,
                            extra.data() + static_cast<uint64_t>(source) * work.extra_bytes,
                            static_cast<size_t>(work.extra_bytes));
                    if (laszip_write_point(writer.handle) || laszip_update_inventory(writer.handle))
                        return fail("cannot write " + params.output.string() + ": " + laszip_message(writer.handle), false);
                    written++;
                    if (i + to >= next_report)
                    {
                        if (progress.cancel)
                            return fail("", true);
                        report_processed(i + to);
                    }
                }
                if (progress.cancel)
                    return fail("", true);
                i = j;
            }
            report(1.0);
        }
        writer.open = false;
        if (laszip_close_writer(writer.handle))
            return fail("cannot finish " + params.output.string() + ": " + laszip_message(writer.handle), false);
    }
    return true;
}

Downsample::Result Downsample::save(const Params& params, const Base& base, Progress& progress)
{
    const auto start = std::chrono::steady_clock::now();
    Result result;
    result.points_in = base.points;
    result.parts = base.parts;
    if (!base_matches(base, params))
    {
        result.error = "the base was calculated for another bucket size";
        return result;
    }
    result.error = thinning_error(params);
    if (!result.error.empty())
        return result;
    if (params.output.empty())
    {
        result.error = "no output file";
        return result;
    }
    result.error = output_error(params);
    if (!result.error.empty())
        return result;
    const fs::path temporary = temporary_output(params);
    std::error_code ec;
    fs::remove(temporary, ec);

    const auto fail = [&](const std::string& error, bool cancelled)
    {
        result.ok = false;
        result.cancelled = cancelled;
        result.error = cancelled ? std::string("cancelled") : error;
        std::error_code remove_ec;
        fs::remove(temporary, remove_ec);
        return result;
    };

    uint64_t written = 0;
    std::string error;
    bool cancelled = false;
    if (!write_points(params, base, progress, temporary, written, error, cancelled))
        return fail(error, cancelled);
    const Estimate expected = estimate(base, params);
    if (written != expected.points_out)
        return fail(
            "internal error: wrote " + std::to_string(written) + " points, the estimate says " + std::to_string(expected.points_out),
            false);
    fs::rename(temporary, params.output, ec);
    if (ec)
        return fail("cannot rename " + temporary.string() + " to " + params.output.string() + ": " + ec.message(), false);
    result.ok = true;
    result.points_out = written;
    result.seconds = seconds_since(start);
    return result;
}
