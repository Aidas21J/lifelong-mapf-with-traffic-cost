#pragma once
#include <chrono>
#include <cstdint>

namespace mapf {

template <typename Duration = std::chrono::nanoseconds>
class Stats {
public:
    Stats() = default;

    [[nodiscard]] double throughput() const;

    [[nodiscard]] double responseTime() const;

    void start();

    void stop(uint16_t goalsReached, uint16_t timepointsElapsed);

private:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    std::optional<TimePoint> m_Start = std::nullopt;

    uint64_t m_GoalsReached = 0;
    Duration m_TotalDuration{0};
    uint64_t m_TimepointsElapsed = 0;
};

}