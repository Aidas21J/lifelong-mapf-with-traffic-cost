#include "AStarSolver.hpp"

#include <algorithm>
#include <queue>
#include <set>
#include <unordered_map>

#include "Assert.hpp"

namespace mapf {

namespace {

struct Node {
    size_t vertexId;
    size_t f;
};

struct NodeCmp {
    bool operator()(const Node& a, const Node& b) const {
        if (a.f != b.f)
            return a.f < b.f;
        return a.vertexId < b.vertexId;
    }
};

}

static std::vector<Vertex> reconstructPath(
    const std::unordered_map<size_t, size_t>& cameFrom,
    const size_t startId,
    const size_t endId,
    const size_t pathDistanceHeuristic) {
    std::vector<Vertex> path;
    path.reserve(pathDistanceHeuristic);
    size_t id = endId;
    path.emplace_back(id);
    while (id != startId) {
        id = cameFrom.at(id);
        path.emplace_back(id);
    }
    std::ranges::reverse(path);
    return path;
}

// Source: https://en.wikipedia.org/wiki/A*_search_algorithm#Pseudocode
std::vector<Vertex> AStarSolver::findShortestPath(
    const GridGraph& graph,
    Vertex start,
    Vertex end) {
    MAPF_ASSERT(start < graph.width() * graph.height());
    MAPF_ASSERT(end < graph.width() * graph.height());

    const VertexCoords startCoords = graph.coords(start);
    const VertexCoords endCoords = graph.coords(end);

    constexpr size_t kInf = std::numeric_limits<size_t>::max();

    auto gScoreOf = [&](const std::unordered_map<size_t, size_t>& m,
                        size_t id) -> size_t {
        auto it = m.find(id);
        return it == m.end() ? kInf : it->second;
    };

    std::set<Node, NodeCmp> openSet;
    std::unordered_map<size_t, size_t> cameFrom;
    std::unordered_map<size_t, size_t> gScores;
    std::unordered_map<size_t, size_t> fScores;

    const size_t startF = GridGraph::heuristic(startCoords, endCoords);
    gScores[start] = 0;
    fScores[start] = startF;
    openSet.insert(Node{start, startF});

    while (!openSet.empty()) {
        const Node currentNode = *openSet.begin();
        openSet.erase(openSet.begin());

        if (currentNode.vertexId == end) {
            return reconstructPath(cameFrom,
                                   start,
                                   end,
                                   GridGraph::heuristic(
                                       startCoords, endCoords));
        }

        std::array<Neighbour, 4> neighbours = {};
        const size_t neighbourCount = graph.neighbours(
            currentNode.vertexId, neighbours);

        for (size_t i = 0; i < neighbourCount; ++i) {
            const auto& neighbour = neighbours[i];

            const size_t tentativeG =
                gScores.at(currentNode.vertexId) + neighbour.distance;

            if (tentativeG < gScoreOf(gScores, neighbour.neighbour)) {
                auto fIt = fScores.find(neighbour.neighbour);
                if (fIt != fScores.end()) {
                    openSet.erase(Node{neighbour.neighbour, fIt->second});
                }

                const size_t f = tentativeG + GridGraph::heuristic(
                                     graph.coords(neighbour.neighbour),
                                     endCoords);

                cameFrom[neighbour.neighbour] = currentNode.vertexId;
                gScores[neighbour.neighbour] = tentativeG;
                fScores[neighbour.neighbour] = f;
                openSet.insert(Node{neighbour.neighbour, f});
            }
        }
    }

    return {};
}

}