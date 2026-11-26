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
        constexpr size_t tMax = 100;
        const std::vector starts = {
            gg.vertex(mapf::VertexCoords(1, 1)),
            gg.vertex(mapf::VertexCoords(4, 1)),
        };
        const std::vector goals = {
            gg.vertex(mapf::VertexCoords(2, 8)),
            gg.vertex(mapf::VertexCoords(1, 8)),
        };
        mapf::PIBTSolver solver(gg, starts, goals);

        for (size_t t = 1; t < tMax; ++t) {
            solver.planNext();

            const auto aCoords = gg.coords(solver.paths()[0].back());
            const auto bCoords = gg.coords(solver.paths()[1].back());
            std::cout
                << t
                << " (" << aCoords.x << ", " << aCoords.y << ") "
                << " (" << bCoords.x << ", " << bCoords.y << ") "
                << std::endl;

            solver.assignTasksForFinishedAgents();
        }
    }
}