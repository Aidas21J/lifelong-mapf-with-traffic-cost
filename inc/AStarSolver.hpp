#pragma once

#include "Cost.hpp"
#include "GridGraph.hpp"

namespace mapf {

namespace astar {

template <typename W, typename C>
concept EdgeWeight = Cost<C>
                     && std::regular_invocable<
                         const W&, Vertex, Vertex>
                     && std::convertible_to<
                         std::invoke_result_t<
                             const W&, Vertex, Vertex>, C>;

template <typename H, typename C>
concept Heuristic = Cost<C>
                    && std::regular_invocable<const H&, Vertex, Vertex>
                    && std::convertible_to<
                        std::invoke_result_t<const H&, Vertex, Vertex>,
                        C>;

}


template <Cost Cost>
class AStarSolver {
public:
    AStarSolver() = default;

    template <
        astar::EdgeWeight<Cost> EdgeWeight,
        astar::Heuristic<Cost> HeuristicFn>
    std::vector<Vertex> shortestPath(
        const GridGraph& graph,
        Vertex start,
        Vertex end,
        EdgeWeight edgeWeight,
        HeuristicFn heuristic);

private:
    static std::vector<Vertex> reconstructPath(
        std::span<const Vertex> cameFrom,
        Vertex start,
        Vertex end);

private:
    static constexpr Vertex INVALID_VERTEX = std::numeric_limits<Vertex>::max();

    struct Node {
        Vertex vertex;
        Cost gScore;
        Cost fScore;
    };

    struct NodeGreater {
        [[nodiscard]] constexpr bool operator()(const Node& a,
                                                const Node& b) const noexcept {
            if (a.fScore != b.fScore) {
                return a.fScore > b.fScore;
            }
            if (a.gScore != b.gScore) {
                return a.gScore < b.gScore;
            }
            return a.vertex > b.vertex;
        }
    };

private:
    std::vector<Vertex> m_CameFrom = {};
    std::vector<Cost> m_GScores = {};
};

}

#include "AStarSolver.inl"