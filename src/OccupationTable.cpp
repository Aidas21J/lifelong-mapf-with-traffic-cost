#include "OccupationTable.hpp"

#include "Assert.hpp"

#include <algorithm>

namespace mapf {

OccupationTable::OccupationTable(const size_t vertexCount)
    : m_OccupiedNow(vertexCount, NO_AGENT),
      m_OccupiedNext(vertexCount, NO_AGENT) {
}


bool OccupationTable::occupiedNow(const Vertex vertex) const {
    MAPF_ASSERT(vertex < m_OccupiedNow.size());
    return m_OccupiedNow[vertex] != NO_AGENT;
}


bool OccupationTable::occupiedNext(const Vertex vertex) const {
    MAPF_ASSERT(vertex < m_OccupiedNext.size());
    return m_OccupiedNext[vertex] != NO_AGENT;
}


void OccupationTable::occupyNow(const Vertex vertex, const Agent agent) {
    MAPF_ASSERT(vertex < m_OccupiedNow.size());
    m_OccupiedNow[vertex] = agent;
}


void OccupationTable::occupyNext(const Vertex vertex, const Agent agent) {
    MAPF_ASSERT(vertex < m_OccupiedNext.size());
    m_OccupiedNext[vertex] = agent;
}


void OccupationTable::freeNow(const Vertex vertex) {
    MAPF_ASSERT(vertex < m_OccupiedNow.size());
    m_OccupiedNow[vertex] = NO_AGENT;
}


void OccupationTable::freeNext(const Vertex vertex) {
    MAPF_ASSERT(vertex < m_OccupiedNext.size());
    m_OccupiedNext[vertex] = NO_AGENT;
}


bool OccupationTable::noOccupiedNow() const {
    return std::ranges::all_of(m_OccupiedNow, [](const Agent agent) {
        return agent == NO_AGENT;
    });
}


bool OccupationTable::noOccupiedNext() const {
    return std::ranges::all_of(m_OccupiedNext, [](const Agent agent) {
        return agent == NO_AGENT;
    });
}


std::optional<Agent> OccupationTable::agentNowOccupying(
    const Vertex vertex) const {
    MAPF_ASSERT(vertex < m_OccupiedNow.size());

    if (const Agent agent = m_OccupiedNow[vertex];
        agent != NO_AGENT) {
        return agent;
    }

    return std::nullopt;
}


std::optional<Agent> OccupationTable::agentNextOccupying(
    const Vertex vertex) const {
    MAPF_ASSERT(vertex < m_OccupiedNext.size());

    if (const Agent agent = m_OccupiedNext[vertex];
        agent != NO_AGENT) {
        return agent;
    }

    return std::nullopt;
}

}