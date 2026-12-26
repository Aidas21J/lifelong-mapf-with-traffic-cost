#include "FlowCounts.hpp"

#include "Assert.hpp"

namespace mapf {

FlowCounts::FlowCounts(const size_t verticesCount)
    : m_FlowCounts(verticesCount, {Distance::zero,
                                   Distance::zero,
                                   Distance::zero,
                                   Distance::zero}) {
}


Distance FlowCounts::count(const Vertex from, const Vertex to) const {
    MAPF_ASSERT(from < m_FlowCounts.size());
    MAPF_ASSERT(to < m_FlowCounts.size());
    MAPF_ASSERT(from != to);

    return m_FlowCounts[from][directionIndex(from, to)];
}


void FlowCounts::increment(const Vertex from, const Vertex to) {
    MAPF_ASSERT(from < m_FlowCounts.size());
    MAPF_ASSERT(to < m_FlowCounts.size());
    MAPF_ASSERT(from != to);

    MAPF_ASSERT(m_FlowCounts[from][directionIndex(from, to)]
        < std::numeric_limits<Distance>::max());

    ++m_FlowCounts[from][directionIndex(from, to)];
}


void FlowCounts::decrement(const Vertex from, const Vertex to) {
    MAPF_ASSERT(from < m_FlowCounts.size());
    MAPF_ASSERT(to < m_FlowCounts.size());
    MAPF_ASSERT(from != to);

    MAPF_ASSERT(0 < m_FlowCounts[from][directionIndex(from, to)]);

    --m_FlowCounts[from][directionIndex(from, to)];
}


void FlowCounts::resetCounts() {
    for (auto& vertex : m_FlowCounts) {
        for (auto& count : vertex) {
            count = Distance::zero;
        }
    }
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