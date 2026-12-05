#include "DistanceTable.hpp"

namespace mapf {

DistanceTable::DistanceTable(const GridGraph& graph)
    : m_Graph(graph),
      m_VerticesCount(static_cast<size_t>(graph.width()) * graph.height()) {
    m_BfsQueue.reserve(m_VerticesCount);
}

const std::vector<Distance>& DistanceTable::getTable(Vertex goal) {
    if (const auto it = m_Cache.find(goal); it != m_Cache.end()) {
        return it->second;
    }

    auto [inserted_it, _]
        = m_Cache.emplace(goal, std::vector(m_VerticesCount, INF_DISTANCE));
    std::vector<Distance>& distances = inserted_it->second;

    m_BfsQueue.clear();
    distances[goal] = 0;
    m_BfsQueue.push_back(goal);

    std::array<Vertex, 4> neighbours = {};
    size_t head = 0;

    while (head < m_BfsQueue.size()) {
        const Vertex curr = m_BfsQueue[head++];
        const uint32_t next_dist = distances[curr] + 1;

        for (const auto& next : m_Graph.neighbourhood(curr, neighbours)) {
            if (distances[next] == INF_DISTANCE) {
                distances[next] = next_dist;
                m_BfsQueue.emplace_back(next);
            }
        }
    }

    return distances;
}


Distance DistanceTable::distance(const Vertex from, const Vertex to) {
    return getTable(to)[from];
}


void DistanceTable::clearCache() {
    m_Cache.clear();
}


}