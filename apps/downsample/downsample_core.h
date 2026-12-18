#pragma once

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Core/system_info.hpp>

struct Downsample
{
    enum class Method
    {
        Median,
        Mean,
        NearestToMedian
    };

    enum class EvenMedian
    {
        MeanOfMiddle,
        Lower
    };

    enum class Rounding
    {
        Nearest,
        Down,
        Up
    };

    enum class MemoryLimit
    {
        PercentOfAvailable,
        Gigabytes
    };

    enum Stage
    {
        StageCountSlabs,
        StageRefineSlabs,
        StageSplit,
        StageCountBuckets,
        StageSave,
        StageCount
    };

    struct Params
    {
        std::filesystem::path input;
        std::filesystem::path output;
        std::filesystem::path work_dir;
        double bucket_x = 0.1;
        double bucket_y = 0.1;
        double bucket_z = 0.1;
        Method method = Method::Median;
        EvenMedian even_median = EvenMedian::MeanOfMiddle;
        bool noise_filter = true;
        uint64_t noise_divisor = 20;
        bool one_per_bucket = false;
        uint64_t divisor = 10;
        Rounding rounding = Rounding::Nearest;
        MemoryLimit memory_limit = MemoryLimit::PercentOfAvailable;
        double memory_percent = 80.0;
        double memory_gb = 4.0;
        uint64_t max_points_in_memory = 0;
    };

    struct InputInfo
    {
        bool ok = false;
        std::string error;
        uint64_t points = 0;
        int version_major = 0;
        int version_minor = 0;
        int point_format = 0;
        int record_length = 0;
        uint64_t file_bytes = 0;
        uint64_t header_bytes = 0;
        double scale[3] = { 0.0, 0.0, 0.0 };
        double offset[3] = { 0.0, 0.0, 0.0 };
        double min[3] = { 0.0, 0.0, 0.0 };
        double max[3] = { 0.0, 0.0, 0.0 };
    };

    struct Progress
    {
        std::atomic<int> stage{ StageCountSlabs };
        std::atomic<double> fraction{ 0.0 };
        std::atomic<bool> cancel{ false };
    };

    struct Work;

    struct Base
    {
        bool ok = false;
        bool cancelled = false;
        std::string error;
        InputInfo input;
        double bucket[3] = { 0.0, 0.0, 0.0 };
        uint64_t points = 0;
        uint64_t buckets = 0;
        std::vector<std::pair<uint64_t, uint64_t>> buckets_by_count;
        uint64_t min_count = 0;
        uint64_t max_count = 0;
        uint64_t median_low = 0;
        uint64_t median_high = 0;
        uint64_t parts = 0;
        uint64_t largest_part = 0;
        uint64_t work_bytes = 0;
        double seconds = 0.0;
        std::shared_ptr<Work> work;

        double median() const
        {
            return 0.5 * (static_cast<double>(median_low) + static_cast<double>(median_high));
        }

        double mean() const
        {
            return buckets == 0 ? 0.0 : static_cast<double>(points) / static_cast<double>(buckets);
        }
    };

    struct Estimate
    {
        bool noise_active = false;
        uint64_t noise_max_count = 0;
        uint64_t noise_buckets = 0;
        uint64_t noise_points = 0;
        bool rounding_active = false;
        uint64_t rounding_max_count = 0;
        uint64_t rounding_buckets = 0;
        uint64_t rounding_points = 0;
        uint64_t buckets_out = 0;
        uint64_t points_out = 0;
        uint64_t bytes_out = 0;
    };

    struct Result
    {
        bool ok = false;
        bool cancelled = false;
        std::string error;
        uint64_t points_in = 0;
        uint64_t points_out = 0;
        uint64_t parts = 0;
        double seconds = 0.0;
    };

    static constexpr double kBytesPerGB = 1024.0 * 1024.0 * 1024.0;

    static const char* stage_name(int stage)
    {
        switch (stage)
        {
        case StageCountSlabs:
            return "Counting points per slab";
        case StageRefineSlabs:
            return "Counting points in large slabs";
        case StageSplit:
            return "Reading points";
        case StageCountBuckets:
            return "Counting points per bucket";
        default:
            return "Computing buckets and saving";
        }
    }

    static const char* method_name(Method method)
    {
        switch (method)
        {
        case Method::Mean:
            return "mean";
        case Method::NearestToMedian:
            return "nearest";
        default:
            return "median";
        }
    }

    static bool parse_method(const std::string& name, Method& method)
    {
        if (name == "median")
            method = Method::Median;
        else if (name == "mean")
            method = Method::Mean;
        else if (name == "nearest")
            method = Method::NearestToMedian;
        else
            return false;
        return true;
    }

    static const char* even_median_name(EvenMedian even)
    {
        return even == EvenMedian::Lower ? "lower" : "mean";
    }

    static bool parse_even_median(const std::string& name, EvenMedian& even)
    {
        if (name == "mean")
            even = EvenMedian::MeanOfMiddle;
        else if (name == "lower")
            even = EvenMedian::Lower;
        else
            return false;
        return true;
    }

    static const char* rounding_name(Rounding rounding)
    {
        switch (rounding)
        {
        case Rounding::Down:
            return "down";
        case Rounding::Up:
            return "up";
        default:
            return "nearest";
        }
    }

    static bool parse_rounding(const std::string& name, Rounding& rounding)
    {
        if (name == "nearest")
            rounding = Rounding::Nearest;
        else if (name == "down")
            rounding = Rounding::Down;
        else if (name == "up")
            rounding = Rounding::Up;
        else
            return false;
        return true;
    }

    static uint64_t memory_budget_bytes(const Params& params)
    {
        if (params.memory_limit == MemoryLimit::Gigabytes)
            return static_cast<uint64_t>(params.memory_gb * kBytesPerGB);
        return static_cast<uint64_t>(static_cast<double>(system_info::getAvailableRAMBytes()) * params.memory_percent / 100.0);
    }

    static std::filesystem::path work_folder(const Params& params)
    {
        if (!params.work_dir.empty())
            return params.work_dir;
        const std::filesystem::path& next_to = params.output.empty() ? params.input : params.output;
        const std::filesystem::path folder = std::filesystem::absolute(next_to).parent_path();
        return folder.empty() ? std::filesystem::path(".") : folder;
    }

    static std::string divisors_error(const Params& params)
    {
        if (params.noise_filter && params.noise_divisor < 1)
            return "the noise divisor must be a whole number of at least 1";
        if (!params.one_per_bucket && params.divisor < 1)
            return "the divisor D must be a whole number of at least 1";
        return {};
    }

    static std::filesystem::path temporary_output(const Params& params)
    {
        std::filesystem::path temporary = params.output;
        temporary += ".downsample.tmp";
        return temporary;
    }

    static std::string output_error(const Params& params)
    {
        if (params.output.empty())
            return {};
        std::error_code ec;
        if (std::filesystem::equivalent(params.input, params.output, ec) && !ec)
            return "the output file is the input file; choose another output file, the input is never overwritten";
        ec.clear();
        if (std::filesystem::equivalent(params.input, temporary_output(params), ec) && !ec)
            return "the temporary file of this output is the input file; choose another output file, the input is never overwritten";
        return {};
    }

    static bool keeps_every_point(const Params& params)
    {
        return !params.one_per_bucket && params.divisor == 1;
    }

    static bool is_noise(uint64_t count, const Base& base, const Params& params)
    {
        const uint64_t noise_divisor = params.noise_divisor;
        if (!params.noise_filter || noise_divisor == 0 || base.buckets == 0)
            return false;
        const uint64_t median_sum = base.median_low + base.median_high;
        if (count > median_sum / 2 / noise_divisor + 1)
            return false;
        return 2 * count * noise_divisor < median_sum;
    }

    static uint64_t points_kept(uint64_t count, const Params& params)
    {
        if (params.one_per_bucket)
            return 1;
        const uint64_t d = params.divisor == 0 ? 1 : params.divisor;
        switch (params.rounding)
        {
        case Rounding::Down:
            return count / d;
        case Rounding::Up:
            return count / d + (count % d != 0 ? 1 : 0);
        default:
            return count / d + (2 * (count % d) >= d ? 1 : 0);
        }
    }

    static Estimate estimate(const Base& base, const Params& params)
    {
        Estimate e;
        e.noise_active = params.noise_filter && params.noise_divisor != 0;
        const uint64_t median_sum = base.median_low + base.median_high;
        e.noise_max_count = e.noise_active && median_sum > 0 ? (median_sum - 1) / (2 * params.noise_divisor) : 0;
        const uint64_t d = params.divisor == 0 ? 1 : params.divisor;
        e.rounding_active = !params.one_per_bucket && params.rounding != Rounding::Up && d > 1;
        e.rounding_max_count = !e.rounding_active ? 0 : (params.rounding == Rounding::Down ? d - 1 : (d - 1) / 2);
        for (const auto& [count, buckets] : base.buckets_by_count)
        {
            if (is_noise(count, base, params))
            {
                e.noise_buckets += buckets;
                e.noise_points += count * buckets;
                continue;
            }
            const uint64_t kept = points_kept(count, params);
            if (kept == 0)
            {
                e.rounding_buckets += buckets;
                e.rounding_points += count * buckets;
                continue;
            }
            e.buckets_out += buckets;
            e.points_out += kept * buckets;
        }
        const InputInfo& in = base.input;
        const double bytes_per_point =
            in.points == 0 ? 0.0 : static_cast<double>(in.file_bytes - std::min(in.file_bytes, in.header_bytes)) / in.points;
        e.bytes_out = in.header_bytes + static_cast<uint64_t>(bytes_per_point * static_cast<double>(e.points_out));
        return e;
    }

    static bool base_matches(const Base& base, const Params& params)
    {
        return base.ok && base.work && base.bucket[0] == params.bucket_x && base.bucket[1] == params.bucket_y &&
            base.bucket[2] == params.bucket_z;
    }

    static uint64_t work_bytes_needed(const InputInfo& info);

    static uint64_t available_disk_bytes(const std::filesystem::path& folder);

    static InputInfo read_input_info(const std::filesystem::path& path);

    static Base analyze(const Params& params, Progress& progress);

    static Result save(const Params& params, const Base& base, Progress& progress);
};
