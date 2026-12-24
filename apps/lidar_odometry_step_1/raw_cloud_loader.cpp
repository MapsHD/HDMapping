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

bool RawCloudLoader::ensure(std::vector<std::vector<Point3Di>>& ppf, size_t i)
{
    if (loaded[i] || done[i] || n[i] == 0)
        return true;
    const auto refuse = [&](const std::string& what, const std::string& why)
    {
        error = "'" + source->chunkName(i) + "' " + what + " (" + why +
            "). If the data folder is on a network or cloud drive, copy it to a local disk and try again.";
        return false;
    };
    if (const std::string why = stamp_change(*this, i); !why.empty())
        return refuse("changed or vanished since it was first read", why);
    try
    {
        ppf[i] = source->loadPoints(i, filter);
    } catch (const std::ios_base::failure& e)
    {
        error = e.what();
        return false;
    }
    if (has_extrinsic)
    {
        for (auto& p : ppf[i])
            p.point = extrinsic * p.point;
    }
    // checked again after the read, so a file replaced while it was being opened is refused too
    std::string why = stamp_change(*this, i);
    if (why.empty() && ppf[i].size() != n[i])
        why = std::to_string(n[i]) + " -> " + std::to_string(ppf[i].size()) + " points";
    else if (why.empty() && (ppf[i].front().timestamp != t_first[i] || ppf[i].back().timestamp != t_last[i]))
        why = "first or last point timestamp differs";
    if (!why.empty())
    {
        std::vector<Point3Di>().swap(ppf[i]);
        return refuse("reads differently than when it was first read", why);
    }
    loaded[i] = 1;
    return true;
}

void RawCloudLoader::release(std::vector<std::vector<Point3Di>>& ppf, size_t i)
{
    if (!loaded[i])
        return;
    std::vector<Point3Di>().swap(ppf[i]);
    loaded[i] = 0;
    done[i] = 1;
}
