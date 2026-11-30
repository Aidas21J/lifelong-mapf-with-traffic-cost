#include <iostream>
#include <sstream>

#include "GridGraph.hpp"
#include "AStarSolver.hpp"
#include "PIBTSolver.hpp"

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

    {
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
        std::cout << "\n\n";
        std::cout << "PIBT example:\n";
        constexpr uint32_t seed = 42;
        constexpr size_t agentCount = 2;
        constexpr size_t tMax = 100;
        mapf::PIBTSolver solver(gg, agentCount, seed);

        for (size_t t = 0; t < tMax; ++t) {
            solver.planNext();

            const auto [ax, ay] = gg.coords(solver.paths()[0].back());
            const auto [bx, by] = gg.coords(solver.paths()[1].back());
            std::cout
                << t + 1
                << " (" << ax << ", " << ay << ") "
                << " (" << bx << ", " << by << ") "
                << std::endl;

            solver.assignTasksForFinishedAgents();
        }
    }
}