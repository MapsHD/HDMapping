#include "raw_cloud_loader.h"

//! Empty if file i still has the size and modification time recorded by load_data, else what differs.
static std::string metadata_change(const RawCloudLoader& L, size_t i)
{
    std::error_code size_error, time_error;
    const auto size = fs::file_size(L.files[i], size_error);
    const auto time = fs::last_write_time(L.files[i], time_error);
    if (time_error)
        return "cannot read its modification time: " + time_error.message();
    if (size != L.file_size[i])
        return size_error ? "cannot read its size: " + size_error.message()
                          : "size " + std::to_string(L.file_size[i]) + " -> " + std::to_string(size) + " bytes";
    if (time != L.file_time[i])
        return "modification time changed";
    return {};
}

bool lazy_ensure(RawCloudLoader* L, std::vector<std::vector<Point3Di>>& ppf, size_t i)
{
    if (!L || L->loaded[i] || L->done[i] || L->n[i] == 0)
        return true;
    const auto refuse = [&](const std::string& what, const std::string& why)
    {
        L->error = "'" + L->files[i] + "' " + what + " (" + why +
            "). If the data folder is on a network or cloud drive, copy it to a local disk and try again.";
        return false;
    };
    if (const std::string why = metadata_change(*L, i); !why.empty())
        return refuse("changed or vanished since it was first read", why);
    ppf[i] = L->load(i);
    // checked again after the read, so a file replaced while it was being opened is refused too
    std::string why = metadata_change(*L, i);
    if (why.empty() && ppf[i].size() != L->n[i])
        why = std::to_string(L->n[i]) + " -> " + std::to_string(ppf[i].size()) + " points";
    else if (why.empty() && (ppf[i].front().timestamp != L->t_first[i] || ppf[i].back().timestamp != L->t_last[i]))
        why = "first or last point timestamp differs";
    if (!why.empty())
    {
        std::vector<Point3Di>().swap(ppf[i]);
        return refuse("reads differently than when it was first read", why);
    }
    L->loaded[i] = 1;
    return true;
}

void lazy_release(RawCloudLoader* L, std::vector<std::vector<Point3Di>>& ppf, size_t i)
{
    if (!L || !L->loaded[i])
        return;
    std::vector<Point3Di>().swap(ppf[i]);
    L->loaded[i] = 0;
    L->done[i] = 1;
}
