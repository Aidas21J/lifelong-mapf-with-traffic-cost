#pragma once

#include "GridGraph.hpp"

namespace mapf {

class AStarSolver {
public:
    AStarSolver() = default;

    static std::vector<Vertex> findShortestPath(
        const GridGraph& graph,
        Vertex start,
        Vertex end);
};

}