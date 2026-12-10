#include "node_cache_prefetcher.h"

#include <utility>

NodeCachePrefetcher::NodeCachePrefetcher(Loader loader)
    : loader_(std::move(loader))
{
    if (!loader_)
    {
        loader_ = [](const WorkerData& files, std::vector<Point3Di>& out)
        {
            return load_intermediate_points(files, out);
        };
    }
    thread_ = std::thread(
        [this]
        {
            run();
        });
}

NodeCachePrefetcher::~NodeCachePrefetcher()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_all();
    thread_.join();
}

void NodeCachePrefetcher::request(const WorkerData& worker_data)
{
    WorkerData files;
    files.intermediate_points_cache_file_name = worker_data.intermediate_points_cache_file_name;
    files.intermediate_points_count = worker_data.intermediate_points_count;
    files.original_points_cache_file_name = worker_data.original_points_cache_file_name;
    files.original_points_count = worker_data.original_points_count;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        files_ = std::move(files);
        requested_ = true;
        ready_ = false;
    }
    cv_.notify_all();
}

bool NodeCachePrefetcher::take(std::vector<Point3Di>& out)
{
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(
        lock,
        [this]
        {
            return ready_;
        });
    ready_ = false;
    out = std::move(points_);
    points_ = {};
    if (error_)
        std::rethrow_exception(std::exchange(error_, nullptr));
    return ok_;
}

void NodeCachePrefetcher::run()
{
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;)
    {
        cv_.wait(
            lock,
            [this]
            {
                return stop_ || requested_;
            });
        if (stop_)
            return;
        requested_ = false;
        const WorkerData files = files_;
        lock.unlock();

        std::vector<Point3Di> points;
        bool ok = false;
        std::exception_ptr error;
        try
        {
            ok = loader_(files, points);
        } catch (...)
        {
            error = std::current_exception();
        }
        if (!ok)
            points.clear();

        lock.lock();
        points_ = std::move(points);
        ok_ = ok;
        error_ = error;
        ready_ = true;
        cv_.notify_all();
    }
}
