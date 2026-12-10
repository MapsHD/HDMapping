#include "cache_writer_pool.h"

#include <algorithm>

CacheWriterPool::CacheWriterPool(size_t threads, size_t max_queued_bytes)
    : max_queued_bytes_(max_queued_bytes)
{
    try
    {
        for (size_t i = 0; i < std::max<size_t>(threads, 1); i++)
            threads_.emplace_back(
                [this]
                {
                    run();
                });
    } catch (...)
    {
        finish();
        throw;
    }
}

CacheWriterPool::~CacheWriterPool()
{
    {
        std::lock_guard lock(mutex_);
        failed_ = true;
    }
    try
    {
        finish();
    } catch (...)
    {
    }
}

bool CacheWriterPool::submit(std::function<bool()> job, size_t bytes)
{
    std::unique_lock lock(mutex_);
    space_.wait(
        lock,
        [this]
        {
            return failed_ || queued_bytes_ <= max_queued_bytes_;
        });
    if (failed_)
        return false;
    queue_.emplace_back(std::move(job), bytes);
    queued_bytes_ += bytes;
    work_.notify_one();
    return true;
}

bool CacheWriterPool::finish()
{
    {
        std::lock_guard lock(mutex_);
        stop_ = true;
    }
    work_.notify_all();
    for (auto& thread : threads_)
        thread.join();
    threads_.clear();

    std::lock_guard lock(mutex_);
    if (exception_)
        std::rethrow_exception(std::exchange(exception_, nullptr));
    return !failed_;
}

void CacheWriterPool::run()
{
    std::unique_lock lock(mutex_);
    for (;;)
    {
        work_.wait(
            lock,
            [this]
            {
                return stop_ || !queue_.empty();
            });
        if (queue_.empty())
            return;
        std::function<bool()> job = std::move(queue_.front().first);
        queued_bytes_ -= queue_.front().second;
        queue_.pop_front();
        space_.notify_all();
        if (failed_)
            continue;

        lock.unlock();
        bool ok = false;
        std::exception_ptr error;
        try
        {
            ok = job();
        } catch (...)
        {
            error = std::current_exception();
        }
        job = nullptr;
        lock.lock();

        if (!ok)
        {
            failed_ = true;
            if (error && !exception_)
                exception_ = error;
            space_.notify_all();
        }
    }
}
