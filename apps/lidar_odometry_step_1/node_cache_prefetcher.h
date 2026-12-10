#pragma once

#include <Core/structures.h>

#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

class NodeCachePrefetcher
{
public:
    using Loader = std::function<bool(const WorkerData& files, std::vector<Point3Di>& out)>;

    explicit NodeCachePrefetcher(Loader loader = {});
    ~NodeCachePrefetcher();

    NodeCachePrefetcher(const NodeCachePrefetcher&) = delete;
    NodeCachePrefetcher& operator=(const NodeCachePrefetcher&) = delete;

    void request(const WorkerData& worker_data);
    bool take(std::vector<Point3Di>& out);

private:
    void run();

    Loader loader_;
    std::mutex mutex_;
    std::condition_variable cv_;
    WorkerData files_;
    std::vector<Point3Di> points_;
    bool ok_ = false;
    std::exception_ptr error_;
    bool requested_ = false;
    bool ready_ = false;
    bool stop_ = false;
    std::thread thread_;
};
