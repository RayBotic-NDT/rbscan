#include "thread_pool.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <limits>
#include <thread>
#include <vector>

namespace detail = raybotic::scan::detail;

TEST(ThreadPool, ClampsTheThreadCount) {
    const unsigned max = detail::max_pool_threads();
    EXPECT_GE(max, 1u);
    const unsigned hw = std::thread::hardware_concurrency();
    if (hw != 0) {
        EXPECT_EQ(max, hw * 2u);
    }

    EXPECT_EQ(detail::clamp_pool_threads(0), 1u);
    EXPECT_EQ(detail::clamp_pool_threads(1), 1u);
    EXPECT_EQ(detail::clamp_pool_threads(max), max);
    EXPECT_EQ(detail::clamp_pool_threads(max + 1), max);
    // "--threads -1" read as unsigned.
    EXPECT_EQ(detail::clamp_pool_threads(std::numeric_limits<unsigned>::max()), max);
}

TEST(ThreadPool, AbsurdRequestStartsAtMostTheMaximum) {
    // Guard: never construct the pool below if the clamp were broken.
    ASSERT_LE(detail::clamp_pool_threads(std::numeric_limits<unsigned>::max()), 1024u);
    detail::ThreadPool pool(std::numeric_limits<unsigned>::max());
    EXPECT_EQ(pool.size(), detail::max_pool_threads());

    std::atomic<int> sum{0};
    std::vector<std::future<void>> done;
    for (int i = 1; i <= 100; ++i) done.push_back(pool.submit([&sum, i] { sum += i; }));
    for (auto& f : done) f.get();
    EXPECT_EQ(sum.load(), 5050);
}

TEST(ThreadPool, ZeroStartsOneThread) {
    detail::ThreadPool pool(0);
    EXPECT_EQ(pool.size(), 1u);
    EXPECT_EQ(pool.submit([] { return 42; }).get(), 42);
}
