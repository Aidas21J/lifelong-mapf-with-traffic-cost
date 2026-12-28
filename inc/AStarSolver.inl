#pragma once

#include <algorithm>
#include <queue>

#include "Assert.hpp"

namespace mapf {

template <Cost Cost>
template <
    astar::EdgeWeight<Cost> EdgeWeight,
    astar::Heuristic<Cost> HeuristicFn>
std::vector<Vertex> AStarSolver<Cost>::shortestPath(
    const GridGraph& graph,
    const Vertex start,
    const Vertex end,
    EdgeWeight edgeWeight,
    HeuristicFn heuristic) {
    const size_t numVertices = graph.vertexCount();
    MAPF_ASSERT(start < numVertices);
    MAPF_ASSERT(end < numVertices);

    m_CameFrom.assign(numVertices, INVALID_VERTEX);
    m_GScores.assign(numVertices, Cost::inf);

    std::priority_queue<Node, std::vector<Node>, NodeGreater> openSet;

    m_GScores[start] = Cost::zero;
    openSet.push(Node{
        .vertex = start,
        .gScore = Cost::zero,
        .fScore = heuristic(start, end),
    });

    while (!openSet.empty()) {
        const auto [vertex, gScore, fScore] = openSet.top();
        openSet.pop();

        if (gScore > m_GScores[vertex]) {
            continue;
        }

        if (vertex == end) {
            return reconstructPath(m_CameFrom, start, end);
        }

        for (std::array<Vertex, 4> neighbours = {};
             const Vertex neighbour : graph.neighbourhood(vertex, neighbours)) {
            if (const Cost tentativeG
                    = m_GScores[vertex] + edgeWeight(vertex, neighbour);
                tentativeG < m_GScores[neighbour]) {
                m_CameFrom[neighbour] = vertex;
                m_GScores[neighbour] = tentativeG;

                openSet.push(Node{
                    .vertex = neighbour,
                    .gScore = m_GScores[neighbour],
                    .fScore = m_GScores[neighbour] + heuristic(neighbour, end),
                });
            }
        }
    }

    return {};
}


template <Cost Cost>
std::vector<Vertex> AStarSolver<Cost>::reconstructPath(
    const std::span<const Vertex> cameFrom,
    const Vertex start,
    const Vertex end) {
    std::vector<Vertex> path;

    for (Vertex v = end; v != start; v = cameFrom[v]) {
        path.emplace_back(v);
    }
    path.emplace_back(start);
    std::ranges::reverse(path);

    return path;
}

}