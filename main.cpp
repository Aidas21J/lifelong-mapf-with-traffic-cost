#include "DistanceTable.hpp"

#include <iostream>
#include <fstream>
#include <random>

#include "GridGraph.hpp"
#include "GuidePlanner.hpp"
#include "Options.hpp"
#include "PIBTSolver.hpp"

#include "VertexAssigner.hpp"
#include "Stats.hpp"
#include "WHCASolver.hpp"

#include <filesystem>

namespace {

struct Result {
    mapf::Stats<> stats;
    std::optional<double> failureRate;
    std::optional<std::size_t> jamStep;
};

mapf::GridGraph loadMap(const std::string& filename);

void checkMoves(const mapf::GridGraph& graph,
                const std::vector<mapf::Vertex>& before,
                const std::vector<mapf::Vertex>& after);

std::optional<std::size_t> findJam(const std::vector<std::size_t>& goals);

Result run(const mapf::GridGraph& graph, const mapf::Options& options);

void printRow(const mapf::Options& options, const Result& result);

}

int main(const int argc, const char* const* argv) {
    constexpr std::string_view CSV_HEADER
        = "map,agents,seed,method,guided,pibt,window,replan,warmup,steps,"
        "throughput,response_ms,failure_rate,jam_step";

    if (argc == 2 && std::string_view(argv[1]) == "--header") {
        std::cout << CSV_HEADER << '\n';
        return 0;
    }

    try {
        const mapf::Options options = mapf::parseOptions(argc, argv);
        const mapf::GridGraph graph = loadMap(options.map);
        if (options.agents > graph.vertices().size()) {
            throw std::invalid_argument("More agents than free cells");
        }
        printRow(options, run(graph, options));
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}

namespace {

mapf::GridGraph loadMap(const std::string& filename) {
    std::ifstream stream(filename);
    if (!stream) {
        throw std::invalid_argument("Cannot open map: " + filename);
    }
    return mapf::GridGraph(stream);
}


void checkMoves(const mapf::GridGraph& graph,
                const std::vector<mapf::Vertex>& before,
                const std::vector<mapf::Vertex>& after) {
    constexpr mapf::Agent NO_AGENT = std::numeric_limits<mapf::Agent>::max();
    std::vector<mapf::Agent> agentBefore(graph.vertexCount(), NO_AGENT);
    std::vector<bool> taken(graph.vertexCount(), false);

    for (mapf::Agent a = 0; a < before.size(); ++a) {
        agentBefore[before[a]] = a;
    }

    for (mapf::Agent a = 0; a < after.size(); ++a) {
        std::array<mapf::Vertex, 5> buffer = {};
        const auto reachable = graph.closedNeighbourhood(before[a], buffer);
        if (std::ranges::find(reachable, after[a]) == reachable.end()) {
            throw std::runtime_error("Agent made an impossible move");
        }

        if (taken[after[a]]) {
            throw std::runtime_error("Two agents in the same cell");
        }
        taken[after[a]] = true;

        const mapf::Agent other = agentBefore[after[a]];
        if (other != NO_AGENT && other != a && after[other] == before[a]) {
            throw std::runtime_error("Two agents swapped places");
        }
    }
}


std::optional<std::size_t> findJam(const std::vector<std::size_t>& goals) {
    constexpr std::size_t BLOCK = 100;

    std::vector<std::size_t> blocks(goals.size() / BLOCK);
    for (std::size_t i = 0; i < blocks.size() * BLOCK; ++i) {
        blocks[i / BLOCK] += goals[i];
    }
    if (blocks.empty()) {
        return std::nullopt;
    }

    const std::size_t best = *std::ranges::max_element(blocks);
    std::size_t first = blocks.size();
    while (first > 0 && 10 * blocks[first - 1] <= best) {
        --first;
    }

    if (blocks.size() - first < 3) {
        return std::nullopt;
    }
    return first * BLOCK;
}


template <typename Solver>
Result run(Solver& solver,
           const mapf::GridGraph& graph,
           const mapf::Options& options) {
    std::mt19937_64 seeder(options.seed);
    mapf::VertexAssigner vertexAssigner(seeder());
    mapf::GuidePlanner guide(graph, options.agents, seeder());

    const std::vector<mapf::AgentPriority> basePriorities
        = mapf::PIBTSolver::indexOrderedPriorities(options.agents);

    mapf::AgentsState state = {};
    state.positions = vertexAssigner.generateStarts(graph, options.agents);
    state.goals = vertexAssigner.generateGoals(graph, state.positions);
    state.priorities = basePriorities;

    const mapf::DistanceTable distances(graph);
    const auto heuristic = [&](const mapf::Agent a, const mapf::Vertex v) {
        return distances.distance(v, state.goals[a]);
    };

    constexpr bool WHCA = std::is_same_v<Solver, mapf::WHCASolver>;
    const auto step = [&] {
        if (options.guided) {
            solver.guidedStep(state, basePriorities, guide, vertexAssigner);
        } else {
            solver.step(state, basePriorities, heuristic, vertexAssigner);
        }
    };

    for (std::size_t t = 0; t < options.warmup; ++t) {
        const std::vector<mapf::Vertex> before = state.positions;
        step();
        checkMoves(graph, before, state.positions);
    }

    if constexpr (WHCA) {
        solver.resetFailureRate();
    }

    Result result;
    std::vector<std::size_t> goals(options.steps);
    for (std::size_t t = 0; t < options.steps; ++t) {
        const std::vector<mapf::Vertex> before = state.positions;

        result.stats.start();
        step();
        goals[t] = state.throughput();
        result.stats.stop(static_cast<std::uint16_t>(goals[t]), 1);

        checkMoves(graph, before, state.positions);
    }

    if constexpr (WHCA) {
        result.failureRate = solver.failureRate();
    }
    result.jamStep = findJam(goals);
    return result;
}


Result run(const mapf::GridGraph& graph, const mapf::Options& options) {
    if (options.method == mapf::Method::WHCA) {
        mapf::WHCASolver solver(graph,
                                options.agents,
                                options.window,
                                options.replanEvery,
                                options.usePibt);
        return run(solver, graph, options);
    }
    mapf::PIBTSolver solver(graph, options.agents);
    return run(solver, graph, options);
}


void printRow(const mapf::Options& options, const Result& result) {
    const bool whca = options.method == mapf::Method::WHCA;

    std::cout << std::filesystem::path(options.map).stem().string() << ','
        << options.agents << ','
        << options.seed << ','
        << (whca ? "whca" : "pibt") << ','
        << options.guided << ','
        << options.usePibt << ','
        << (whca ? options.window : 0) << ','
        << (whca ? options.replanEvery : 0) << ','
        << options.warmup << ','
        << options.steps << ','
        << result.stats.throughput() << ','
        << 1e-6 * result.stats.responseTime() << ',';

    // Values that do not apply stay empty.
    if (result.failureRate) {
        std::cout << *result.failureRate;
    }
    std::cout << ',';
    if (result.jamStep) {
        std::cout << *result.jamStep;
    }
    std::cout << '\n';
}

}