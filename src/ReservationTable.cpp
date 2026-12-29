#include "ReservationTable.hpp"

#include "Assert.hpp"

#include <algorithm>

namespace mapf {

ReservationTable::ReservationTable(const std::size_t vertexCount,
                                   const std::size_t window)
    : m_VertexCount(vertexCount),
      m_Agents((window + 1) * vertexCount, NO_AGENT) {
}


void ReservationTable::clear() {
    std::ranges::fill(m_Agents, NO_AGENT);
}


void ReservationTable::reserve(const std::vector<Vertex>& path, const Agent a) {
    for (std::size_t t = 0; t < path.size(); ++t) {
        m_Agents[t * m_VertexCount + path[t]] = a;
    }
}


bool ReservationTable::canMove(const Vertex from,
                               const Vertex to,
                               const std::size_t t) const {
    if (at(to, t + 1) != NO_AGENT) {
        return false;
    }
    const Agent other = at(to, t);
    return other == NO_AGENT || at(from, t + 1) != other;
}


Agent ReservationTable::at(const Vertex v, const std::size_t t) const {
    MAPF_ASSERT(v < m_VertexCount);
    MAPF_ASSERT(t * m_VertexCount + v < m_Agents.size());

    return m_Agents[t * m_VertexCount + v];
}

}