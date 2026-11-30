#include <iostream>
#include <fstream>

#include "GridGraph.hpp"
#include "PIBTSolver.hpp"

#include "Timer.hpp"

int main() {
    std::ifstream graphStream("../maps/warehouse.map");

    const mapf::GridGraph gg(graphStream);

    std::cout << "Width:  " << gg.width() << std::endl;
    std::cout << "Height: " << gg.height() << std::endl;

    {
        Timer outer("Total");
        std::cout << "\n\n";
        std::cout << "PIBT example:\n";
        constexpr uint32_t seed = 42;
        constexpr size_t agentCount = 2000;
        constexpr size_t tMax = 100;
        mapf::PIBTSolver solver(gg, agentCount, seed);

        double totalThroughput = 0.0;
        double totalTime = 0.0;
        for (size_t t = 0; t < tMax; ++t) {
            std::cout << "Iteration: " << t << '\n';

            Timer inner;

            solver.planNext();

            totalTime += 1e-3 * inner.micros();

            const auto throughput = solver.tasksFinished();
            std::cout << throughput << "\n";
            totalThroughput += static_cast<double>(throughput);

            solver.assignTasksForFinishedAgents();
        }

        std::cout << "\n\n";
        std::cout << "Avg. throughput: " << totalThroughput / tMax << std::endl;
        std::cout << "Avg. time: " << totalTime / tMax << " ms" << std::endl;
    }
}