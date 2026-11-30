#include <iostream>
#include <sstream>

#include "GridGraph.hpp"
#include "AStarSolver.hpp"
#include "PIBTSolver.hpp"

#include "Timer.hpp"

int main() {
    std::istringstream graphStream(R""""(
type octile
height 32
width 32
map
@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@
@..@..@.........................
@..@..@.........................
@..@..@..@@@@@@@@@@@@@..@@@@..@.
@.....@..............@..@..@..@.
@.....@..............@..@..@..@.
@..@@@@@@@..@@@@@@@@@@..@..@@@@.
@...........@...........@.....@.
@...........@...........@.....@.
@@@@@@@@@@@@@..@@@@..@@@@..@@@@@
@..............@.....@..@..@....
@..............@.....@..@..@....
@..@@@@@@@@@@@@@@@@@@@..@..@@@@.
@..............@.....@.....@....
@..............@.....@.....@....
@..@@@@@@@..@@@@..@..@@@@..@..@@
@..@........@.....@........@..@.
@..@........@.....@........@..@.
@@@@..@@@@..@..@@@@..@@@@@@@..@.
@.....@.....@..@.....@........@.
@.....@.....@..@.....@........@.
@..@..@@@@@@@..@..@@@@..@@@@@@@.
@..@........@..@..@..@..@.......
@..@........@..@..@..@..@.......
@..@@@@..@@@@..@@@@..@..@@@@@@@.
@..@..@.................@.......
@..@..@.................@.......
@..@..@@@@@@@@@@..@@@@@@@..@@@@.
@..@..@........@..@........@..@.
@..@..@........@..@........@..@.
@..@..@@@@..@..@..@@@@..@@@@..@.
@.....@.....@...........@.......
)"""");

    const mapf::GridGraph gg(graphStream);

    std::cout << "Width:  " << gg.width() << std::endl;
    std::cout << "Height: " << gg.height() << std::endl;

    if (false) {
        std::cout << "\n\n";
        std::cout << "A* example:\n";
        const auto solution = mapf::AStarSolver::findShortestPath(gg, 33, 63);

        for (const auto& step : solution) {
            const auto coords = gg.coords(step);
            std::cout
                << step << ' '
                << '(' << coords.x << ", " << coords.y << ')'
                << std::endl;
        }
    }

    {
        Timer outer("Total");
        std::cout << "\n\n";
        std::cout << "PIBT example:\n";
        constexpr uint32_t seed = 42;
        constexpr size_t agentCount = 10;
        constexpr size_t tMax = 100;
        mapf::PIBTSolver solver(gg, agentCount, seed);

        for (size_t t = 0; t < tMax; ++t) {
            Timer inner("Iteration " + std::to_string(t + 1));

            solver.planNext();
            solver.assignTasksForFinishedAgents();
        }
    }
}