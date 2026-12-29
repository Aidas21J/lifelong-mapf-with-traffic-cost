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
#include "WHCASolver.hpp"

#define MAP_ROOM 1
#define MAP_WAREHOUSE 2
#define MAP_SORTATION 3

#define METHOD_PIBT 1
#define METHOD_WHCA 2

#define MAP MAP_SORTATION
#define METHOD METHOD_WHCA
#define GUIDED true

int main() {
#if MAP == MAP_WAREHOUSE
    const std::string mapFilename = "../maps/warehouse.map";
    constexpr size_t agentCountIncrement = 2000;
    constexpr size_t agentCountMax = 12'000;
#elif MAP == MAP_ROOM
    const std::string mapFilename = "../maps/room-64-64-8.map";
    constexpr size_t agentCountIncrement = 500;
    constexpr size_t agentCountMax = 3000;
#elif MAP == MAP_SORTATION
    const std::string mapFilename = "../maps/sortation-small.map";
    constexpr size_t agentCountIncrement = 200;
    constexpr size_t agentCountMax = 1000;
#else
#error "Unknown MAP"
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
        constexpr size_t warmupRounds = 500;
        constexpr size_t measuredRounds = 500;

        std::mt19937_64 seeder(seed);

        mapf::VertexAssigner vertexAssigner(seeder());

#if METHOD == METHOD_PIBT
        mapf::PIBTSolver solver(gg, agentCount);
#elif METHOD == METHOD_WHCA
        constexpr size_t window = 8;
        constexpr size_t replanEvery = 4;
        mapf::WHCASolver solver(gg, agentCount, window, replanEvery);
#else
#error "Unknown METHOD"
#endif

        std::vector<mapf::AgentPriority> basePriorities
            = mapf::PIBTSolver::indexOrderedPriorities(agentCount);

        mapf::AgentsState state = {};
        state.positions = vertexAssigner.generateStarts(gg, agentCount);
        state.goals = vertexAssigner.generateGoals(gg, state.positions);
        state.priorities = basePriorities;

#if GUIDED
        mapf::GuidePlanner gh(gg, agentCount, seeder());
#else
        mapf::DistanceTable distanceTable(gg);
        auto heuristic = [&distanceTable, &state](const mapf::Agent a,
                                                  const mapf::Vertex v) {
            return distanceTable.distance(v, state.goals[a]);
        };
#endif

        for (size_t t = 0; t < warmupRounds; ++t) {
#if GUIDED
            solver.guidedStep(state, basePriorities, gh, vertexAssigner);
#else
            solver.step(state, basePriorities, heuristic, vertexAssigner);
#endif
        }

        mapf::Stats stats;

        for (size_t t = 0; t < measuredRounds; ++t) {
            stats.start();
#if GUIDED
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