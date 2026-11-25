#include "../inc/AStarSolver.hpp"

#include <algorithm>
#include <queue>
#include <set>
#include <unordered_map>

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

static std::vector<size_t> reconstructPath(
    const std::unordered_map<size_t, size_t>& cameFrom,
    const size_t startId,
    const size_t endId,
    const size_t pathDistanceHeuristic) {
    std::vector<size_t> path;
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
std::vector<size_t> AStarSolver::findShortestPath(
    const GridGraph& graph,
    size_t startId,
    size_t endId) {
    const size_t vertexCount = graph.width() * graph.height();
    MAPF_ASSERT(startId < vertexCount);
    MAPF_ASSERT(endId < vertexCount);

    const GridGraph::Vertex start = graph.vertex(startId);
    const GridGraph::Vertex end = graph.vertex(endId);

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

    const size_t startF = GridGraph::heuristic(start, end);
    gScores[startId] = 0;
    fScores[startId] = startF;
    openSet.insert(Node{startId, startF});

    while (!openSet.empty()) {
        const Node currentNode = *openSet.begin();
        openSet.erase(openSet.begin());

        if (currentNode.vertexId == endId) {
            return reconstructPath(cameFrom,
                                   startId,
                                   endId,
                                   GridGraph::heuristic(start, end));
        }

        std::array<GridGraph::Neighbour, 4> neighbours = {};
        const size_t neighbourCount = graph.neighbours(
            currentNode.vertexId, neighbours);

        for (size_t i = 0; i < neighbourCount; ++i) {
            const auto& neighbour = neighbours[i];

            const size_t tentativeG =
                gScores.at(currentNode.vertexId) + neighbour.distance;

            if (tentativeG < gScoreOf(gScores, neighbour.id)) {
                auto fIt = fScores.find(neighbour.id);
                if (fIt != fScores.end()) {
                    openSet.erase(Node{neighbour.id, fIt->second});
                }

                const size_t f = tentativeG + GridGraph::heuristic(
                                     graph.vertex(neighbour.id), end);

                cameFrom[neighbour.id] = currentNode.vertexId;
                gScores[neighbour.id] = tentativeG;
                fScores[neighbour.id] = f;
                openSet.insert(Node{neighbour.id, f});
            }
        }
    }

    return {};
}

}