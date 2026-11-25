#pragma once

#include "GridGraph.hpp"

namespace mapf {

class AStarSolver {
public:
    AStarSolver() = default;

    static std::vector<size_t> findShortestPath(
        const GridGraph& graph,
        size_t startId,
        size_t endId);
};

}