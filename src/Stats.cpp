#include "Stats.hpp"

#include "Assert.hpp"

using namespace std::chrono;

namespace mapf {

template <typename Duration>
double Stats<Duration>::throughput() const {
    if (m_TimepointsElapsed <= 0) {
        return 0.0;
    }
    return static_cast<double>(m_GoalsReached)
           / static_cast<double>(m_TimepointsElapsed);
}

template <typename Duration>
double Stats<Duration>::responseTime() const {
    if (m_TimepointsElapsed <= 0) {
        return 0.0;
    }
    return duration<double, typename Duration::period>(m_TotalDuration).count()
           / static_cast<double>(m_TimepointsElapsed);
}


template <typename Duration>
void Stats<Duration>::start() {
    m_Start = Clock::now();
}


template <typename Duration>
void Stats<Duration>::stop(const uint16_t goalsReached,
                           const uint16_t timepointsElapsed) {
    const TimePoint end = Clock::now();

    if (!m_Start) {
#ifndef NDEBUG
        MAPF_ASSERT(false);
#else
        return;
#endif
    }

    const TimePoint start = *m_Start;
    const Duration duration = duration_cast<Duration>(end - start);

    m_Start = std::nullopt;
    m_GoalsReached += goalsReached;
    m_TimepointsElapsed += timepointsElapsed;
    m_TotalDuration += duration;
}

template class Stats<nanoseconds>;
template class Stats<microseconds>;
template class Stats<milliseconds>;
template class Stats<seconds>;

}