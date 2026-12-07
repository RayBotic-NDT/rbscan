#pragma once

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <mutex>
#include <thread>
#include <vector>

namespace raybotic::scan::detail {

/// Most threads a pool starts: twice the hardware threads (16 when unknown).
/// More only adds context switches, and a bogus request (e.g. -1 read as
/// unsigned = 4294967295) must not try to start billions of threads.
inline unsigned max_pool_threads() {
    const unsigned hw = std::thread::hardware_concurrency();
    return hw == 0 ? 16u : std::max(1u, hw * 2u);
}

/// Thread count a pool really starts for a request: at least 1, at most
/// max_pool_threads().
inline unsigned clamp_pool_threads(unsigned requested) {
    return std::clamp(requested, 1u, max_pool_threads());
}

/// Fixed-size pool for chunk compression.
class ThreadPool {
  public:
    explicit ThreadPool(unsigned threads) {
        threads = clamp_pool_threads(threads);
        workers_.reserve(threads);
        for (unsigned i = 0; i < threads; ++i) {
            workers_.emplace_back([this] { run(); });
        }
    }

    ~ThreadPool() {
        {
            std::scoped_lock lock(mutex_);
            stop_ = true;
        }
        cv_.notify_all();
        for (auto& w : workers_) w.join();
    }

    /// Number of worker threads.
    std::size_t size() const { return workers_.size(); }

    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;

    template <class F>
    auto submit(F&& f) -> std::future<decltype(f())> {
        using R = decltype(f());
        auto task = std::make_shared<std::packaged_task<R()>>(std::forward<F>(f));
        auto future = task->get_future();
        {
            std::scoped_lock lock(mutex_);
            jobs_.emplace_back([task] { (*task)(); });
        }
        cv_.notify_one();
        return future;
    }

  private:
    void run() {
        for (;;) {
            std::function<void()> job;
            {
                std::unique_lock lock(mutex_);
                cv_.wait(lock, [this] { return stop_ || !jobs_.empty(); });
                if (stop_ && jobs_.empty()) return;
                job = std::move(jobs_.front());
                jobs_.pop_front();
            }
            job();
        }
    }

    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<std::function<void()>> jobs_;
    std::vector<std::thread> workers_;
    bool stop_{false};
};

}  // namespace raybotic::scan::detail
