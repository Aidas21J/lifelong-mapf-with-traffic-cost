#pragma once

#include "Distance.hpp"

namespace mapf {

struct TrafficCost {
    Distance primary;
    Distance secondary;

    static const TrafficCost zero;
    static const TrafficCost inf;

    constexpr auto operator<=>(const TrafficCost&) const noexcept = default;

    friend constexpr TrafficCost operator+(const TrafficCost a,
                                           const TrafficCost b) noexcept {
        return {
            .primary = a.primary + b.primary,
            .secondary = a.secondary + b.secondary,
        };
    }
};

constexpr TrafficCost TrafficCost::zero{
    .primary = Distance::zero,
    .secondary = Distance::zero,
};
constexpr TrafficCost TrafficCost::inf{
    .primary = Distance::inf,
    .secondary = Distance::inf,
};

}