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

mapf::GridGraph loadMap(const std::string& filename);

mapf::Stats<> run(const mapf::GridGraph& graph, const mapf::Options& options);

void printRow(const mapf::Options& options, const mapf::Stats<>& stats);

}

int main(const int argc, const char* const* argv) {
    constexpr std::string_view CSV_HEADER
        = "map,agents,seed,method,guided,pibt,window,replan,warmup,steps,"
        "throughput,response_ms";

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


template <typename Solver>
mapf::Stats<> run(Solver& solver,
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

    const auto step = [&] {
        if (options.guided) {
            solver.guidedStep(state, basePriorities, guide, vertexAssigner);
        } else {
            solver.step(state, basePriorities, heuristic, vertexAssigner);
        }
    };

    for (std::size_t t = 0; t < options.warmup; ++t) {
        step();
    }

    mapf::Stats stats;
    for (std::size_t t = 0; t < options.steps; ++t) {
        stats.start();
        step();
        stats.stop(static_cast<std::uint16_t>(state.throughput()), 1);
    }
    return stats;
}


mapf::Stats<> run(const mapf::GridGraph& graph, const mapf::Options& options) {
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


void printRow(const mapf::Options& options, const mapf::Stats<>& stats) {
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
        << stats.throughput() << ','
        << 1e-6 * stats.responseTime() << '\n';
}

}