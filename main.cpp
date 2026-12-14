#include "DistanceTable.hpp"

#include <iostream>
#include <fstream>

#include "GridGraph.hpp"
#include "PIBTSolver.hpp"

#include "Timer.hpp"
#include "VertexAssigner.hpp"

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

        mapf::VertexAssigner vertexAssigner(seed);
        mapf::PIBTSolver solver(gg, agentCount);

        mapf::AgentsState state = {};
        state.positions = vertexAssigner.generateStarts(gg, agentCount);
        state.goals = vertexAssigner.generateGoals(gg, state.positions);
        state.priorities = solver.initialPriorities();

        mapf::DistanceTable distanceTable(gg);
        auto heuristic = [&distanceTable, &state](const mapf::Agent a,
                                                  const mapf::Vertex v) {
            return distanceTable.distance(v, state.goals[a]);
        };

        for (size_t t = 0; t < warmupRounds; ++t) {
            state.positions = solver.planNext(state.positions,
                                              state.goals,
                                              state.priorities,
                                              heuristic);

            vertexAssigner.assignNewGoalsToFinishedAgents(
                gg,
                state.positions,
                state.goals);
        }

        double throughput = 0.0;
        double response = 0.0;

        for (size_t t = 0; t < measuredRounds; ++t) {
            Timer inner;

            state.positions = solver.planNext(state.positions,
                                              state.goals,
                                              state.priorities,
                                              heuristic);

            throughput += static_cast<double>(state.throughput());

            vertexAssigner.assignNewGoalsToFinishedAgents(
                gg,
                state.positions,
                state.goals);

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