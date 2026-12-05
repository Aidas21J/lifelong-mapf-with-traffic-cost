#pragma once
#include <cstdint>
#include <limits>

namespace mapf {

typedef uint32_t Distance;
constexpr Distance INF_DISTANCE = std::numeric_limits<Distance>::max();

}