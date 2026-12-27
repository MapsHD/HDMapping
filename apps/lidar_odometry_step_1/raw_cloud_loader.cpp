#include "raw_cloud_loader.h"

//! Empty if chunk i still has the stamp recorded by load_data, else what differs.
static std::string stamp_change(const RawCloudLoader& L, size_t i)
{
    const ChunkStamp now = L.source->stamp(i);
    if (!now.valid)
        return "cannot read its size or modification time";
    if (now.size != L.stamp[i].size)
        return "size " + std::to_string(L.stamp[i].size) + " -> " + std::to_string(now.size) + " bytes";
    if (now.time != L.stamp[i].time)
        return "modification time changed";
    return {};
}

RawCloudLoader::ReadResult RawCloudLoader::read(size_t i) const
{
    const auto refuse = [&](const std::string& what, const std::string& why)
    {
        return ReadResult{ {},
                           "'" + source->chunkName(i) + "' " + what + " (" + why +
                               "). If the data folder is on a network or cloud drive, copy it to a local disk and try again." };
    };
    if (const std::string why = stamp_change(*this, i); !why.empty())
        return refuse("changed or vanished since it was first read", why);
    std::vector<Point3Di> points;
    try
    {
        points = source->loadPoints(i, filter);
    } catch (const std::ios_base::failure& e)
    {
        return { {}, e.what() };
    }
    if (has_extrinsic)
    {
        for (auto& p : points)
            p.point = extrinsic * p.point;
    }
    // checked again after the read, so a file replaced while it was being opened is refused too
    std::string why = stamp_change(*this, i);
    if (why.empty() && points.size() != n[i])
        why = std::to_string(n[i]) + " -> " + std::to_string(points.size()) + " points";
    else if (why.empty() && (points.front().timestamp != t_first[i] || points.back().timestamp != t_last[i]))
        why = "first or last point timestamp differs";
    if (!why.empty())
        return refuse("reads differently than when it was first read", why);
    return { std::move(points), {} };
}

void RawCloudLoader::start_read(size_t i)
{
    pending[i] = std::async(
        std::launch::async,
        [this, i]
        {
            return read(i);
        });
}

void RawCloudLoader::read_ahead()
{
    constexpr size_t max_reads = 4; // each one costs as much memory as a loaded file
    while (pending.size() < max_reads)
    {
        size_t next = n.size();
        for (size_t i = 0; i < n.size(); i++)
        {
            if (!loaded[i] && !done[i] && n[i] != 0 && !pending.contains(i) && (next == n.size() || t_first[i] < t_first[next]))
                next = i;
        }
        if (next == n.size())
            return;
        start_read(next);
    }
}

bool RawCloudLoader::ensure(std::vector<std::vector<Point3Di>>& ppf, size_t i)
{
    if (loaded[i] || done[i] || n[i] == 0)
        return true;
    if (!pending.contains(i))
        start_read(i);
    read_ahead();
    std::future<ReadResult> started = std::move(pending[i]);
    pending.erase(i);
    ReadResult result = started.get();
    if (!result.error.empty())
    {
        error = std::move(result.error);
        return false;
    }
    ppf[i] = std::move(result.points);
    loaded[i] = 1;
    return true;
}

void RawCloudLoader::release(std::vector<std::vector<Point3Di>>& ppf, size_t i)
{
    if (!loaded[i])
    {
        done[i] = 1;
        pending.erase(i); // waits for the read
        return;
    }
    std::vector<Point3Di>().swap(ppf[i]);
    loaded[i] = 0;
    done[i] = 1;
}

void RawCloudLoader::drop_read_ahead()
{
    pending.clear();
}
