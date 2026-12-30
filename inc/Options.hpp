#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace mapf {

enum class Method { PIBT, WHCA };

struct Options {
    std::string map;
    std::size_t agents = 0;
    std::uint64_t seed = 42;

    std::optional<Method> method;
    bool guided = false;

    std::size_t window = 8;
    std::size_t replanEvery = 4;
    bool usePibt = true;

    std::size_t warmup = 500;
    std::size_t steps = 500;
};

[[nodiscard]] Options parseOptions(int argc, const char* const* argv);

}