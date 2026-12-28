#include "FlowCounts.hpp"

#include "Assert.hpp"

namespace mapf {

FlowCounts::FlowCounts(const size_t verticesCount)
    : m_FlowCounts(verticesCount, {Distance::zero,
                                   Distance::zero,
                                   Distance::zero,
                                   Distance::zero}),
      m_Entering(verticesCount, Distance::zero) {
}


Distance FlowCounts::count(const Vertex from, const Vertex to) const {
    MAPF_ASSERT(from < m_FlowCounts.size());
    MAPF_ASSERT(to < m_FlowCounts.size());
    MAPF_ASSERT(from != to);

    return m_FlowCounts[from][directionIndex(from, to)];
}


Distance FlowCounts::entering(const Vertex v) const {
    MAPF_ASSERT(v < m_Entering.size());
    return m_Entering[v];
}


void FlowCounts::addPath(const std::span<const Vertex> path) {
    for (std::size_t i = 1; i < path.size(); ++i) {
        increment(path[i - 1], path[i]);
    }
}


void FlowCounts::removePath(const std::span<const Vertex> path) {
    for (std::size_t i = 1; i < path.size(); ++i) {
        decrement(path[i - 1], path[i]);
    }
}


Distance FlowCounts::vertexCost(const Distance n) {
    return (n - Distance(1)) / Distance(2);
}


void FlowCounts::increment(const Vertex from, const Vertex to) {
    MAPF_ASSERT(from < m_FlowCounts.size());
    MAPF_ASSERT(to < m_FlowCounts.size());
    MAPF_ASSERT(from != to);

    MAPF_ASSERT(m_FlowCounts[from][directionIndex(from, to)] < Distance::inf);

    ++m_FlowCounts[from][directionIndex(from, to)];
    m_Contraflow = m_Contraflow + count(to, from);
    const Distance n = m_Entering[to]++;
    m_VertexCost = m_VertexCost + vertexCost(n + Distance(1)) - vertexCost(n);
    ++m_Length;
}


void FlowCounts::decrement(const Vertex from, const Vertex to) {
    MAPF_ASSERT(from < m_FlowCounts.size());
    MAPF_ASSERT(to < m_FlowCounts.size());
    MAPF_ASSERT(from != to);

    MAPF_ASSERT(Distance::zero < m_FlowCounts[from][directionIndex(from, to)]);

    --m_FlowCounts[from][directionIndex(from, to)];
    m_Contraflow = m_Contraflow - count(to, from);
    const Distance n = --m_Entering[to];
    m_VertexCost = m_VertexCost + vertexCost(n) - vertexCost(n + Distance(1));
    --m_Length;
}


size_t FlowCounts::directionIndex(const Vertex from, const Vertex to) {
    MAPF_ASSERT(from != to);
    // LEFT:
    //   from == to + 1
    //   => a == false, b == false
    //   => 00
    // UP:
    //   from > to + 1
    //   => a == false, b == true
    //   => 01
    // RIGHT:
    //   from + 1 == to
    //   => a == true, b == false
    //   => 10
    // DOWN:
    //   from + 1 < to
    //   => a == true, b == true
    //   => 11
    const bool a = from < to;
    const bool b = from + 1 < to | from > to + 1;
    return (a << 1) | b;
}

}