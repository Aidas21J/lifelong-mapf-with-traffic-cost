#include "DistanceTable.hpp"

namespace mapf {

DistanceTable::DistanceTable(const GridGraph& graph)
    : m_Graph(graph) {
    m_BfsQueue.reserve(m_Graph.vertexCount());
}

const std::vector<Distance>& DistanceTable::getTable(Vertex goal) const {
    if (const auto it = m_Cache.find(goal); it != m_Cache.end()) {
        return it->second;
    }

    auto [inserted_it, _] = m_Cache.emplace(
        goal,
        std::vector(m_Graph.vertexCount(), Distance::inf));
    std::vector<Distance>& distances = inserted_it->second;

    m_BfsQueue.clear();
    distances[goal] = Distance::zero;
    m_BfsQueue.push_back(goal);

    std::array<Vertex, 4> neighbours = {};
    size_t head = 0;

    while (head < m_BfsQueue.size()) {
        const Vertex curr = m_BfsQueue[head++];
        const Distance nextDistance = distances[curr] + Distance(1);

        for (const auto& next : m_Graph.neighbourhood(curr, neighbours)) {
            if (distances[next] == Distance::inf) {
                distances[next] = nextDistance;
                m_BfsQueue.emplace_back(next);
            }
        }
    }

    return distances;
}


Distance DistanceTable::distance(const Vertex from, const Vertex to) const {
    return getTable(to)[from];
}


void DistanceTable::clearCache() const {
    m_Cache.clear();
}


}