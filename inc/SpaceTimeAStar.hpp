#pragma once

#include "Distance.hpp"
#include "GridGraph.hpp"
#include "ReservationTable.hpp"

#include <queue>

namespace mapf {

class SpaceTimeAStar {
public:
    SpaceTimeAStar(std::size_t vertexCount, std::size_t window);

    template <typename H>
    [[nodiscard]] std::vector<Vertex> findPath(
        const GridGraph& graph,
        const ReservationTable& reservations,
        Vertex start,
        Vertex goal,
        const H& heuristic);

private:
    struct Node {
        std::uint64_t search = 0;
        Distance g;
        Vertex parent = NO_VERTEX;
    };

    struct OpenEntry {
        Distance f;
        Distance g;
        std::size_t t;
        Vertex v;

        bool operator<(const OpenEntry& other) const {
            return f != other.f ? f > other.f : t < other.t;
        }
    };

    [[nodiscard]] Node& node(Vertex v, std::size_t t);

    [[nodiscard]] std::vector<Vertex> extractPath(Vertex last);

private:
    std::size_t m_VertexCount;
    std::size_t m_Window;

    std::vector<Node> m_Nodes;
    std::uint64_t m_Search = 0;
};

}


namespace mapf {

template <typename H>
std::vector<Vertex> SpaceTimeAStar::findPath(
    const GridGraph& graph,
    const ReservationTable& reservations,
    const Vertex start,
    const Vertex goal,
    const H& heuristic) {
    ++m_Search;
    std::priority_queue<OpenEntry> open;

    const auto push = [&](const Vertex v,
                          const std::size_t t,
                          const Distance g,
                          const Vertex parent) {
        Node& n = node(v, t);
        if (n.search == m_Search && n.g <= g) {
            return;
        }
        n = {.search = m_Search, .g = g, .parent = parent};
        open.push({.f = g + heuristic(v), .g = g, .t = t, .v = v});
    };

    push(start, 0, Distance::zero, NO_VERTEX);

    while (!open.empty()) {
        const auto [f, g, t, v] = open.top();
        open.pop();

        if (node(v, t).g < g) {
            continue;
        }
        if (t == m_Window) {
            return extractPath(v);
        }

        for (std::array<Vertex, 5> buffer = {};
             const Vertex to : graph.closedNeighbourhood(v, buffer)) {
            if (reservations.canMove(v, to, t)) {
                const bool restsAtGoal = v == goal && to == goal;
                push(to, t + 1, g + Distance(restsAtGoal ? 0 : 1), v);
            }
        }
    }

    return {};
}

}