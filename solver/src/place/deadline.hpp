// Wall-clock deadline shared by every phase (docs/ALGO.md §3 watchdog). steady_clock based,
// copyable, thread-safe to read. A Deadline may also carry a shared cancel flag.
#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>

namespace place {

struct Deadline {
    using Clock = std::chrono::steady_clock;
    Clock::time_point end = Clock::time_point::max();
    const std::atomic<bool>* cancel = nullptr;   // optional: expired() once it reads true

    static Deadline never() { return {}; }
    static Deadline in(double seconds) {
        Deadline d;
        d.end = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
        return d;
    }
    static Deadline at(Clock::time_point t) {
        Deadline d;
        d.end = t;
        return d;
    }
    bool expired() const {
        if (cancel && cancel->load(std::memory_order_relaxed)) return true;
        return end != Clock::time_point::max() && Clock::now() >= end;
    }
    double remaining() const {
        if (end == Clock::time_point::max()) return 1e300;
        return std::chrono::duration<double>(end - Clock::now()).count();
    }
    // The earlier of this deadline and now + seconds (keeps the cancel flag).
    Deadline within(double seconds) const {
        Deadline d = *this;
        const Deadline o = in(seconds);
        d.end = std::min(end, o.end);
        return d;
    }
};

}  // namespace place
