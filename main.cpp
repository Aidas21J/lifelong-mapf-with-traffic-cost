#include "Assert.hpp"

#include <iostream>
#include <fstream>

#include "GridGraph.hpp"
#include "PIBTSolver.hpp"

#include "Timer.hpp"
#include "VertexAssigner.hpp"

static uint64_t currentThroughput(const std::vector<mapf::Vertex>& positions,
                                  const std::vector<mapf::Vertex>& goals) {
    MAPF_ASSERT(positions.size() == goals.size());
    uint64_t tasksFinished = 0;

    for (mapf::Agent a = 0; a < positions.size(); ++a) {
        tasksFinished += positions[a] == goals[a];
    }

    return tasksFinished;
}

int main() {
    std::ifstream graphStream("../maps/room-64-64-8.map");

    const mapf::GridGraph gg(graphStream);

    std::cout << "Width:  " << gg.width() << std::endl;
    std::cout << "Height: " << gg.height() << std::endl;

    for (size_t agentCount = 500; agentCount <= 3000; agentCount += 500) {
        Timer outer("Total");

        std::cout
            << std::endl
            << std::endl
            << "Agents: " << agentCount << std::endl;

        constexpr uint32_t seed = 42;
        constexpr size_t warmupRounds = 500;
        constexpr size_t measuredRounds = 200;
        mapf::VertexAssigner goalAssigner(seed);
        auto positions = goalAssigner.generateStarts(gg, agentCount);
        auto goals = goalAssigner.generateGoals(gg, positions);
        mapf::PIBTSolver solver(gg, agentCount);

        std::vector next(positions.size(), mapf::NO_VERTEX);
        std::vector priorities = solver.initialPriorities();

        for (size_t t = 0; t < warmupRounds; ++t) {
            next = solver.planNext(positions, goals, priorities);
            positions = std::move(next);

            goalAssigner.assignNewGoalsToFinishedAgents(gg, positions, goals);
        }

        double throughput = 0.0;
        double response = 0.0;

        for (size_t t = 0; t < measuredRounds; ++t) {
            Timer inner;

            next = solver.planNext(positions, goals, priorities);
            positions = std::move(next);

            throughput += static_cast<double>(
                currentThroughput(positions, goals));

            goalAssigner.assignNewGoalsToFinishedAgents(gg, positions, goals);

            response += inner.micros();
        }

        throughput /= measuredRounds;
        response /= measuredRounds;

        std::cout
            << "Avg. throughput: " << throughput << std::endl
            << "Avg. response: " << 1e-3 * response << " ms" << std::endl
            << std::endl;
    }
}