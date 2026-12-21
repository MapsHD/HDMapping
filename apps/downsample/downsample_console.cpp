#include "downsample_console.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <string_view>
#include <thread>

namespace fs = std::filesystem;

static Downsample::Progress console_progress_state;

Histogram make_histogram(const Downsample::Base& base, double ratio)
{
    Histogram h;
    const auto& counts = base.buckets_by_count;
    if (counts.empty())
        return h;
    uint64_t low = 1;
    size_t i = 0;
    while (low <= base.max_count)
    {
        const uint64_t high = std::max<uint64_t>(low + 1, static_cast<uint64_t>(std::ceil(static_cast<double>(low) * ratio)));
        uint64_t buckets = 0;
        uint64_t points = 0;
        while (i < counts.size() && counts[i].first < high)
        {
            buckets += counts[i].second;
            points += counts[i].first * counts[i].second;
            i++;
        }
        h.edges.push_back(std::max(1.0, static_cast<double>(low) - 0.5));
        h.buckets.push_back(buckets);
        h.points.push_back(points);
        h.plot_buckets.push_back(static_cast<double>(buckets));
        low = high;
    }
    h.edges.push_back(static_cast<double>(low) - 0.5);
    h.plot_buckets.push_back(0.0);
    return h;
}

double percent(uint64_t part, uint64_t whole)
{
    return whole == 0 ? 0.0 : 100.0 * static_cast<double>(part) / static_cast<double>(whole);
}

double gigabytes(uint64_t bytes)
{
    return static_cast<double>(bytes) / Downsample::kBytesPerGB;
}

double megabytes(uint64_t bytes)
{
    return static_cast<double>(bytes) / (1024.0 * 1024.0);
}

void print_usage(const std::string& title, const char* program)
{
    const std::string name = fs::path(program).stem().string();
    std::cout << title << "\n\n"
              << "USAGE:\n"
              << "   " << name << "                                  open the window\n"
              << "   " << name << " <input.laz>                      open the window with the input loaded\n"
              << "   " << name << " <input.laz> <output.laz> [bucket size] [options]\n"
              << "   " << name << " <input.laz> --analyze [bucket size] [options]\n\n"
              << "where\n"
              << "   <input.laz>                 Point cloud to thin (LAS or LAZ, point formats 0-3 and 6-8)\n"
              << "   <output.laz>                Thinned point cloud to write (LAS or LAZ, by extension)\n"
              << "   [bucket size]               Edge of a cubic bucket in metres (default 0.1)\n\n"
              << "Buckets are anchored at (0, 0, 0). After noise removal, each bucket is split into\n"
              << "groups of consecutive input records. Median and mean can create new points.\n"
              << "Example: 94 points with divisor 10 and nearest rounding give 9 groups and 9 points.\n"
              << "Use --one-per-bucket for one point per bucket that passes the noise filter.\n"
              << "If the input folder is read-only, set --work-dir to a writable folder for large clouds.\n\n"
              << "options\n"
              << "   --bucket-xyz <x> <y> <z>    Bucket edges in metres, one per axis\n"
              << "   --method median|mean|nearest\n"
              << "                               Point made from each group (default median):\n"
              << "                               median or mean of each value separately, or the measured point\n"
              << "                               nearest to the median position\n"
              << "   --even-median mean|lower    Median of an even number of values: mean of the two middle values\n"
              << "                               (default) or the lower one\n"
              << "   --noise-threshold <N>       Remove buckets with N or fewer points before thinning\n"
              << "                               (whole number >= 1, default 1).\n"
              << "   --no-noise-filter           Skip the noise filter (it is on by default)\n"
              << "   --divisor <D>               A bucket with n points keeps n / D points (whole number >= 1,\n"
              << "                               default 10; D = 1 copies points in surviving buckets)\n"
              << "   --rounding nearest|down|up  Rounding of n / D (default nearest, half up)\n"
              << "   --one-per-bucket            Keep one point per bucket instead of n / D\n"
              << "   --analyze                   Only print the bucket statistics and the estimate, write nothing\n"
              << "   --memory-percent <p>        Memory limit in % of the available RAM (default 80)\n"
              << "   --memory-gb <g>             Fixed memory limit (1 GB = 1024^3 bytes)\n"
              << "   --work-dir <folder>         Folder for work files (default: folder of the input file)\n"
              << "   --max-points-in-memory <n>  Additional cap on points in a part (0 disables this cap)\n"
              << "   -h, /h, --help, /?          Show this help and exit\n\n";
}

static bool parse_double(const std::string& text, double& value)
{
    try
    {
        size_t used = 0;
        value = std::stod(text, &used);
        return used == text.size() && std::isfinite(value);
    } catch (const std::exception&)
    {
        return false;
    }
}

static bool parse_uint(const std::string& text, uint64_t& value)
{
    if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos)
        return false;
    try
    {
        size_t used = 0;
        value = std::stoull(text, &used);
        return used == text.size();
    } catch (const std::exception&)
    {
        return false;
    }
}

static std::string parse_command_line(int argc, char** argv, Downsample::Params& p, bool& analyze_only)
{
    analyze_only = false;
    std::vector<std::string> positional;
    for (int i = 1; i < argc; i++)
    {
        const std::string arg(argv[i]);
        const auto value = [&](int needed)
        {
            return i + needed < argc;
        };
        const auto invalid = [&]()
        {
            return "invalid or missing value for " + arg;
        };
        if (arg == "--bucket-xyz")
        {
            if (!value(3) || !parse_double(argv[i + 1], p.bucket_x) || !parse_double(argv[i + 2], p.bucket_y) ||
                !parse_double(argv[i + 3], p.bucket_z) || p.bucket_x <= 0.0 || p.bucket_y <= 0.0 || p.bucket_z <= 0.0)
                return invalid();
            i += 3;
        }
        else if (arg == "--method")
        {
            if (!value(1) || !Downsample::parse_method(argv[i + 1], p.method))
                return invalid();
            i += 1;
        }
        else if (arg == "--even-median")
        {
            if (!value(1) || !Downsample::parse_even_median(argv[i + 1], p.even_median))
                return invalid();
            i += 1;
        }
        else if (arg == "--noise-threshold")
        {
            if (!value(1) || !parse_uint(argv[i + 1], p.noise_threshold) || p.noise_threshold == 0)
                return invalid();
            i += 1;
        }
        else if (arg == "--no-noise-filter")
            p.noise_filter = false;
        else if (arg == "--divisor")
        {
            if (!value(1) || !parse_uint(argv[i + 1], p.divisor) || p.divisor == 0)
                return invalid();
            i += 1;
        }
        else if (arg == "--rounding")
        {
            if (!value(1) || !Downsample::parse_rounding(argv[i + 1], p.rounding))
                return invalid();
            i += 1;
        }
        else if (arg == "--one-per-bucket")
            p.one_per_bucket = true;
        else if (arg == "--analyze")
            analyze_only = true;
        else if (arg == "--memory-percent")
        {
            if (!value(1) || !parse_double(argv[i + 1], p.memory_percent) || p.memory_percent <= 0.0 || p.memory_percent > 100.0)
                return invalid();
            p.memory_limit = Downsample::MemoryLimit::PercentOfAvailable;
            i += 1;
        }
        else if (arg == "--memory-gb")
        {
            if (!value(1) || !parse_double(argv[i + 1], p.memory_gb) || !Downsample::valid_memory_gb(p.memory_gb))
                return invalid();
            p.memory_limit = Downsample::MemoryLimit::Gigabytes;
            i += 1;
        }
        else if (arg == "--work-dir")
        {
            if (!value(1) || !*argv[i + 1] || std::string_view(argv[i + 1]).starts_with("--"))
                return invalid();
            p.work_dir = fs::path(argv[i + 1]);
            i += 1;
        }
        else if (arg == "--max-points-in-memory")
        {
            if (!value(1) || !parse_uint(argv[i + 1], p.max_points_in_memory))
                return invalid();
            i += 1;
        }
        else if (arg.rfind("--", 0) == 0)
            return "unknown option " + arg;
        else
            positional.push_back(arg);
    }
    const size_t files = analyze_only ? 1 : 2;
    if (positional.size() < files)
        return "missing input or output file";
    if (positional.size() > files + 1)
        return "unexpected argument " + positional[files + 1];
    if (positional[0].empty())
        return "empty input file";
    if (!analyze_only && positional[1].empty())
        return "empty output file";
    p.input = fs::path(positional[0]);
    if (!analyze_only)
        p.output = fs::path(positional[1]);
    if (positional.size() == files + 1)
    {
        if (!parse_double(positional[files], p.bucket_x) || p.bucket_x <= 0.0)
            return "invalid bucket size: " + positional[files];
        p.bucket_y = p.bucket_x;
        p.bucket_z = p.bucket_x;
    }
    return {};
}

static void report_progress(const std::atomic<bool>& done)
{
    int reported_stage = -1;
    bool reported_partial = false;
    auto reported_at = std::chrono::steady_clock::now();
    while (!done)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const int stage = console_progress_state.stage.load();
        const double fraction = console_progress_state.fraction.load();
        const auto now = std::chrono::steady_clock::now();
        if (stage != reported_stage)
            reported_partial = false;
        const bool partial = fraction > 0.0 && fraction < 1.0;
        if (!done && (stage != reported_stage || (partial && !reported_partial) || now - reported_at >= std::chrono::seconds(2)))
        {
            spdlog::info("{}: {:.1f}%", Downsample::stage_name(stage), 100.0 * fraction);
            reported_stage = stage;
            reported_partial |= partial;
            reported_at = now;
        }
    }
}

static void print_base(const Downsample::Base& b, const Downsample::Params& p)
{
    spdlog::info(
        "{} points in {} buckets of {} x {} x {} m, points per bucket: min {}, median {}, mean {:.2f}, max {}",
        b.points,
        b.buckets,
        b.bucket[0],
        b.bucket[1],
        b.bucket[2],
        b.min_count,
        b.median(),
        b.mean(),
        b.max_count);
    const Histogram h = make_histogram(b, 2.0);
    for (size_t i = 0; i < h.buckets.size(); i++)
    {
        if (h.buckets[i] == 0)
            continue;
        const uint64_t low = static_cast<uint64_t>(h.edges[i] + 0.5);
        const uint64_t high = static_cast<uint64_t>(h.edges[i + 1] + 0.5) - 1;
        spdlog::info(
            "  {:>8} - {:<8} points: {:>12} buckets ({:5.1f}%), {:>14} points ({:5.1f}%)",
            low,
            high,
            h.buckets[i],
            percent(h.buckets[i], b.buckets),
            h.points[i],
            percent(h.points[i], b.points));
    }
    if (b.parts == 0)
        spdlog::info("cloud fits in memory, no work files");
    else
        spdlog::info("{} part(s), {:.1f} GB of work files", b.parts, gigabytes(b.work_bytes));

    const Downsample::Estimate e = Downsample::estimate(b, p);
    if (e.noise_active)
        spdlog::info(
            "noise (buckets with at most {} points): {} buckets ({:.2f}%), {} points ({:.2f}%) removed",
            e.noise_max_count,
            e.noise_buckets,
            percent(e.noise_buckets, b.buckets),
            e.noise_points,
            percent(e.noise_points, b.points));
    if (e.rounding_active)
        spdlog::info(
            "rounding (buckets with at most {} points): {} buckets ({:.2f}%), {} points ({:.2f}%) removed",
            e.rounding_max_count,
            e.rounding_buckets,
            percent(e.rounding_buckets, b.buckets),
            e.rounding_points,
            percent(e.rounding_points, b.points));
    spdlog::info(
        "{}: {} points ({:.2f}% of input) from {} buckets, estimated file size {:.1f} MB ({} B)",
        p.one_per_bucket ? std::string("one point per bucket")
                         : "divisor " + std::to_string(p.divisor) + ", rounding " + Downsample::rounding_name(p.rounding),
        e.points_out,
        percent(e.points_out, b.points),
        e.buckets_out,
        megabytes(e.bytes_out),
        e.bytes_out);
}

static void cancel_on_signal(int)
{
    console_progress_state.cancel = true;
}

int run_console(const std::string& title, int argc, char** argv)
{
    Downsample::Params p;
    bool analyze_only = false;
    const std::string argument_error = parse_command_line(argc, argv, p, analyze_only);
    if (!argument_error.empty())
    {
        std::cerr << "Error: " << argument_error << '\n';
        print_usage(title, argv[0]);
        return 2;
    }
    std::signal(SIGINT, cancel_on_signal);
    spdlog::info(
        "{}, bucket {} x {} x {} m, method {}, even median {}, noise filter {}, memory limit {}, work files in {}",
        p.input.string(),
        p.bucket_x,
        p.bucket_y,
        p.bucket_z,
        Downsample::method_name(p.method),
        Downsample::even_median_name(p.even_median),
        p.noise_filter ? "threshold " + std::to_string(p.noise_threshold) : std::string("off"),
        p.memory_limit == Downsample::MemoryLimit::Gigabytes
            ? fmt::format("{} GB", p.memory_gb)
            : fmt::format("{}% (currently {:.2f} GB)", p.memory_percent, gigabytes(Downsample::memory_budget_bytes(p))),
        Downsample::work_folder(p).string());

    if (!analyze_only)
    {
        const std::string error = Downsample::output_error(p);
        if (!error.empty())
        {
            spdlog::error("{}", error);
            return 2;
        }
    }

    Downsample::Base b;
    std::atomic<bool> done{ false };
    std::thread analysis(
        [&]()
        {
            b = Downsample::analyze(p, console_progress_state);
            done = true;
        });
    report_progress(done);
    analysis.join();
    if (!b.ok)
    {
        if (b.cancelled)
            spdlog::warn("cancelled");
        else
            spdlog::error("{}", b.error);
        return 1;
    }
    print_base(b, p);
    if (analyze_only)
        return 0;

    Downsample::Result result;
    done = false;
    std::thread saving(
        [&]()
        {
            result = Downsample::save(p, b, console_progress_state);
            done = true;
        });
    report_progress(done);
    saving.join();
    if (!result.ok)
    {
        if (result.cancelled)
            spdlog::warn("cancelled, nothing saved");
        else
            spdlog::error("{}", result.error);
        return 1;
    }
    spdlog::info(
        "saved {}: {} of {} points, {:.1f} s in total", p.output.string(), result.points_out, result.points_in, b.seconds + result.seconds);
    return 0;
}
