#pragma once

#include "Agent.hpp"
#include "GridGraph.hpp"

#include <vector>
#include <limits>

namespace mapf {

class ReservationTable {
public:
    ReservationTable(std::size_t vertexCount, std::size_t window);

    void clear();

    void reserve(const std::vector<Vertex>& path, Agent a);

    [[nodiscard]] bool canMove(Vertex from, Vertex to, std::size_t t) const;

private:
    [[nodiscard]] Agent at(Vertex v, std::size_t t) const;

private:
    static constexpr Agent NO_AGENT = std::numeric_limits<Agent>::max();

    std::size_t m_VertexCount;
    std::vector<Agent> m_Agents;
};

}