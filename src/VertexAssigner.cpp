#include "VertexAssigner.hpp"

#include "Assert.hpp"

#include <algorithm>

namespace mapf {


VertexAssigner::VertexAssigner(const std::mt19937_64::result_type seed) noexcept
    : m_Generator(seed) {
}


std::vector<Vertex> VertexAssigner::generateStarts(
    const GridGraph& graph,
    const size_t count) {
    std::vector<Vertex> starts = graph.vertices();
    std::ranges::shuffle(starts, m_Generator);

    MAPF_ASSERT(count <= starts.size());
    starts.resize(count);

    return starts;
}


std::vector<Vertex> VertexAssigner::generateGoals(
    const GridGraph& graph,
    const std::vector<Vertex>& starts) {
    std::vector<Vertex> goals = {};

    goals.reserve(starts.size());
    for (const auto& vertex : starts) {
        goals.emplace_back(this->assignGoal(graph, vertex));
    }

    return goals;
}


Vertex VertexAssigner::assignGoal(const GridGraph& graph,
                                  const Vertex current) {
    MAPF_ASSERT(graph.exists(current));

    const std::vector<Vertex>& freeCells = graph.vertices();

    std::size_t index = m_Generator() % (freeCells.size() - 1);
    index += freeCells[index] >= current;

    const Vertex goal = freeCells[index];
    MAPF_ASSERT(graph.exists(goal));

    return goal;
}


}