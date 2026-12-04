#pragma once

#include "DistanceTable.hpp"
#include "GridGraph.hpp"

#include <vector>

namespace mapf {

class FlowCounts {
public:
    FlowCounts() = delete;

    explicit FlowCounts(size_t verticesCount);

    [[nodiscard]] Distance count(Vertex from, Vertex to) const;

    void increment(Vertex from, Vertex to);

    void decrement(Vertex from, Vertex to);

    void resetCounts();

private:
    static size_t directionIndex(Vertex from, Vertex to);

private:
    std::vector<std::array<Distance, 4> > m_FlowCounts;
};

}