#include "AStarSolver.hpp"

#if 0
#include <algorithm>
#include <queue>

#include "Assert.hpp"

namespace mapf {

namespace {

struct Node {
    Vertex vertex;
    Distance gScore;
    Distance fScore;
};

struct NodeGreater {
    [[nodiscard]] constexpr bool operator()(
        const Node& a,
        const Node& b) const noexcept {
        if (a.fScore != b.fScore) {
            return a.fScore > b.fScore;
        }
        if (a.gScore != b.gScore) {
            return a.gScore < b.gScore;
        }
        return a.vertex > b.vertex;
    }
};

std::vector<Vertex> reconstructPath(
    const std::span<const Vertex> cameFrom,
    const Vertex start,
    const Vertex end,
    const Distance pathDistanceHeuristic) {
    std::vector<Vertex> path;

    path.reserve(pathDistanceHeuristic);
    for (Vertex v = end; v != start; v = cameFrom[v]) {
        path.emplace_back(v);
    }
    std::ranges::reverse(path);

    return path;
}

}


template <typename HeuristicFn>
std::vector<Vertex> AStarSolver::findShortestPath(
    const GridGraph& graph,
    const Vertex start,
    const Vertex end,
    HeuristicFn heuristic) {
    const size_t numVertices = graph.vertexCount();
    MAPF_ASSERT(start < numVertices);
    MAPF_ASSERT(end < numVertices);

    m_CameFrom.assign(numVertices, INVALID_VERTEX);
    m_GScores.assign(numVertices, INF_DISTANCE);

    std::priority_queue<Node, std::vector<Node>, NodeGreater> openSet;

    m_GScores[start] = 0;
    openSet.push(Node{
        .vertex = start,
        .gScore = 0,
        .fScore = heuristic(start, end),
    });

    std::array<Vertex, 4> neighbours = {};

    while (!openSet.empty()) {
        const auto [vertex, gScore, fScore] = openSet.top();
        openSet.pop();

        if (gScore > m_GScores[vertex]) {
            continue;
        }

        if (vertex == end) {
            return reconstructPath(
                m_CameFrom,
                start,
                end,
                heuristic(start, end));
        }

        for (const Vertex neighbour : graph.neighbourhood(vertex, neighbours)) {
            constexpr Distance edgeLength = 1;

            if (const Distance tentativeG = m_GScores[vertex] + edgeLength;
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

}
#endif