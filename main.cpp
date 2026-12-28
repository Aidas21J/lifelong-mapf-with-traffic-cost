#include "DistanceTable.hpp"

#include <iostream>
#include <fstream>
#include <random>

#include "GridGraph.hpp"
#include "GuidePlanner.hpp"
#include "PIBTSolver.hpp"

#include "Timer.hpp"
#include "VertexAssigner.hpp"
#include "Stats.hpp"

int main() {
#if 0
    const std::string mapFilename = "../maps/warehouse.map";
    constexpr size_t agentCountIncrement = 2000;
    constexpr size_t agentCountMax = 12'000;
#else
    const std::string mapFilename = "../maps/room-64-64-8.map";
    constexpr size_t agentCountIncrement = 500;
    constexpr size_t agentCountMax = 3000;
#endif
    static_assert(agentCountMax % agentCountIncrement == 0, "Infinite loop!");

    std::ifstream graphStream(mapFilename);

    const mapf::GridGraph gg(graphStream);

    std::cout << "Width:  " << gg.width() << std::endl;
    std::cout << "Height: " << gg.height() << std::endl;

    for (size_t agentCount = agentCountIncrement;
         agentCount <= agentCountMax;
         agentCount += agentCountIncrement) {
        Timer outer("Total");

        std::cout
            << std::endl
            << "Agents: " << agentCount << std::endl;

        constexpr uint32_t seed = 42;
        constexpr size_t warmupRounds = 0;
        constexpr size_t measuredRounds = 640;

        std::mt19937_64 seeder(seed);

        mapf::VertexAssigner vertexAssigner(seeder());
        mapf::PIBTSolver solver(gg, agentCount);

        std::vector<mapf::AgentPriority> basePriorities
            = mapf::PIBTSolver::indexOrderedPriorities(agentCount);

        mapf::AgentsState state = {};
        state.positions = vertexAssigner.generateStarts(gg, agentCount);
        state.goals = vertexAssigner.generateGoals(gg, state.positions);
        state.priorities = basePriorities;

#define GUIDED
#ifdef GUIDED
        mapf::GuidePlanner gh(gg, agentCount, seeder());
#else
        mapf::DistanceTable distanceTable(gg);
        auto heuristic = [&distanceTable, &state](const mapf::Agent a,
                                                  const mapf::Vertex v) {
            return distanceTable.distance(v, state.goals[a]);
        };
#endif

        for (size_t t = 0; t < warmupRounds; ++t) {
#ifdef GUIDED
            solver.guidedStep(state, basePriorities, gh, vertexAssigner);
#else
            solver.step(state, basePriorities, heuristic, vertexAssigner);
#endif
        }

        mapf::Stats stats;

        for (size_t t = 0; t < measuredRounds; ++t) {
            stats.start();
#ifdef GUIDED
            solver.guidedStep(state, basePriorities, gh, vertexAssigner);
#else
            solver.step(state, basePriorities, heuristic, vertexAssigner);
#endif
            stats.stop(static_cast<uint16_t>(state.throughput()), 1);
        }

        std::cout
            << "Avg. throughput: " << stats.throughput() << "\n"
            << "Avg. response: " << 1e-6 * stats.responseTime() << " ms\n";
    }
}