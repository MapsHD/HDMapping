#pragma once

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

class CacheWriterPool
{
public:
    CacheWriterPool(size_t threads, size_t max_queued_bytes);
    ~CacheWriterPool();
    CacheWriterPool(const CacheWriterPool&) = delete;
    CacheWriterPool& operator=(const CacheWriterPool&) = delete;

    bool submit(std::function<bool()> job, size_t bytes);
    bool finish();

private:
    void run();

    std::mutex mutex_;
    std::condition_variable work_, space_;
    std::deque<std::pair<std::function<bool()>, size_t>> queue_;
    size_t queued_bytes_ = 0;
    const size_t max_queued_bytes_;
    bool stop_ = false;
    bool failed_ = false;
    std::exception_ptr exception_;
    std::vector<std::thread> threads_;
};
