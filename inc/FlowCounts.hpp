#pragma once

#include "Distance.hpp"
#include "GridGraph.hpp"

#include <vector>

namespace mapf {

class FlowCounts {
public:
    FlowCounts() = delete;

    explicit FlowCounts(size_t verticesCount);

    [[nodiscard]] Distance count(Vertex from, Vertex to) const;

    [[nodiscard]] Distance entering(Vertex v) const;

    void addPath(std::span<const Vertex> path);

    void removePath(std::span<const Vertex> path);

    [[nodiscard]] Distance totalContraflow() const { return m_Contraflow; }

    [[nodiscard]] Distance totalVertexCost() const { return m_VertexCost; }

    [[nodiscard]] Distance totalLength() const { return m_Length; }

    [[nodiscard]] static Distance vertexCost(Distance n);

private:
    void increment(Vertex from, Vertex to);

    void decrement(Vertex from, Vertex to);

    static size_t directionIndex(Vertex from, Vertex to);

private:
    std::vector<std::array<Distance, 4> > m_FlowCounts;
    std::vector<Distance> m_Entering;

    Distance m_Contraflow = Distance::zero;
    Distance m_VertexCost = Distance::zero;
    Distance m_Length = Distance::zero;
};

}