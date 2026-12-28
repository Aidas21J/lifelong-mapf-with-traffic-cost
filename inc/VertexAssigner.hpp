#pragma once

#include "GridGraph.hpp"

#include <random>

namespace mapf {

class VertexAssigner {
public:
    explicit VertexAssigner(
        std::mt19937_64::result_type seed = std::random_device{}()) noexcept;

    [[nodiscard]] std::vector<Vertex> generateStarts(
        const GridGraph& graph,
        size_t count);

    [[nodiscard]] std::vector<Vertex> generateGoals(
        const GridGraph& graph,
        const std::vector<Vertex>& starts);

    [[nodiscard]] Vertex assignGoal(const GridGraph& graph, Vertex current);

    void assignNewGoalsToFinishedAgents(
        const GridGraph& graph,
        const std::vector<Vertex>& positions,
        std::vector<Vertex>& goals);

private:
    void shuffleFirstN(std::vector<Vertex>& vector, std::size_t n);

private:
    std::mt19937 m_Generator;
};

}