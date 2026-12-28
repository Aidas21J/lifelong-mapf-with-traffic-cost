#pragma once

#include <compare>
#include <cstdint>
#include <limits>

namespace mapf {

class Distance {
public:
    using DistanceValue = std::uint32_t;

    static const Distance zero;
    static const Distance inf;

    constexpr explicit Distance(const DistanceValue distance = 0) noexcept
        : m_Distance(distance) {
    }

    constexpr auto operator<=>(const Distance&) const noexcept = default;

    friend constexpr Distance operator+(const Distance a,
                                        const Distance b) noexcept {
        return Distance(a.m_Distance < INF - b.m_Distance
                            ? a.m_Distance + b.m_Distance
                            : INF);
    }

    constexpr Distance& operator++() noexcept {
        if (m_Distance < INF) {
            ++m_Distance;
        }
        return *this;
    }

    constexpr Distance operator++(int) noexcept {
        const Distance copy = *this;
        ++*this;
        return copy;
    }

    friend constexpr Distance operator-(const Distance a,
                                        const Distance b) noexcept {
        return Distance(a.m_Distance < b.m_Distance
                            ? ZERO
                            : a.m_Distance - b.m_Distance);
    }

    constexpr Distance& operator--() noexcept {
        if (m_Distance > ZERO) {
            --m_Distance;
        }
        return *this;
    }

    constexpr Distance operator--(int) noexcept {
        const Distance copy = *this;
        --*this;
        return copy;
    }

    friend constexpr Distance operator*(const Distance a,
                                        const Distance b) noexcept {
        return Distance(a.m_Distance * b.m_Distance);
    }

    friend constexpr Distance operator/(const Distance a,
                                        const Distance b) noexcept {
        return Distance(b.m_Distance > ZERO
                            ? a.m_Distance / b.m_Distance
                            : INF);
    }

private:
    static constexpr DistanceValue ZERO = 0;
    static constexpr DistanceValue INF
        = std::numeric_limits<DistanceValue>::max();

    DistanceValue m_Distance;
};

constexpr Distance Distance::zero{ZERO};
constexpr Distance Distance::inf{INF};

}