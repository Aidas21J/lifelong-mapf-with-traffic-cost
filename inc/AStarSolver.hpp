#pragma once

#include "GridGraph.hpp"

namespace mapf {

class AStarSolver {
public:
    AStarSolver() = default;

    template <typename HeuristicFn>
    std::vector<Vertex> findShortestPath(
        const GridGraph& graph,
        Vertex start,
        Vertex end,
        HeuristicFn heuristic);

private:
    static constexpr Vertex INVALID_VERTEX = std::numeric_limits<Vertex>::max();

    std::vector<Vertex> m_CameFrom = {};
    std::vector<Distance> m_GScores = {};
};

}