#include "Options.hpp"

#include <charconv>
#include <stdexcept>

namespace mapf {

namespace {

std::uint64_t parseNumber(const std::string_view name,
                          const std::string_view text) {
    std::uint64_t value = 0;
    const char* const end = text.data() + text.size();
    if (const auto [last, error]
            = std::from_chars(text.data(), end, value);
        error != std::errc{} || last != end) {
        throw std::invalid_argument(
            std::string(name)
            + " needs a whole number, got '"
            + std::string(text)
            + "'");
    }
    return value;
}


Method parseMethod(const std::string_view text) {
    if (text == "pibt") {
        return Method::PIBT;
    }
    if (text == "whca") {
        return Method::WHCA;
    }
    throw std::invalid_argument("--method must be pibt or whca");
}


void validate(const Options& options) {
    if (options.map.empty()) {
        throw std::invalid_argument("--map is required");
    }
    if (options.agents == 0) {
        throw std::invalid_argument("--agents must be at least 1");
    }
    if (!options.method) {
        throw std::invalid_argument("--method is required");
    }
    if (options.steps == 0) {
        throw std::invalid_argument("--steps must be at least 1");
    }
    if (options.replanEvery == 0 || options.replanEvery > options.window) {
        throw std::invalid_argument("--replan must be from 1 to --window");
    }
    if (options.method == Method::PIBT && !options.usePibt) {
        throw std::invalid_argument("--no-pibt only works with whca");
    }
}

}


Options parseOptions(const int argc, const char* const* argv) {
    Options options;

    for (int i = 1; i < argc; ++i) {
        const std::string_view name = argv[i];

        if (name == "--guided") {
            options.guided = true;
            continue;
        }
        if (name == "--no-pibt") {
            options.usePibt = false;
            continue;
        }

        if (i + 1 == argc) {
            throw std::invalid_argument(
                "Unknown option or missing value: " + std::string(name));
        }
        const std::string_view value = argv[++i];

        if (name == "--map") {
            options.map = value;
        } else if (name == "--agents") {
            options.agents = parseNumber(name, value);
        } else if (name == "--seed") {
            options.seed = parseNumber(name, value);
        } else if (name == "--method") {
            options.method = parseMethod(value);
        } else if (name == "--window") {
            options.window = parseNumber(name, value);
        } else if (name == "--replan") {
            options.replanEvery = parseNumber(name, value);
        } else if (name == "--warmup") {
            options.warmup = parseNumber(name, value);
        } else if (name == "--steps") {
            options.steps = parseNumber(name, value);
        } else {
            throw std::invalid_argument(
                "Unknown option: " + std::string(name));
        }
    }

    validate(options);
    return options;
}


}