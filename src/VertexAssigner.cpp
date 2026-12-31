#include "VertexAssigner.hpp"

#include "Agent.hpp"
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

    MAPF_ASSERT(count <= starts.size());
    shuffleFirstN(starts, count);
    starts.resize(count);

    return starts;
}


std::vector<Vertex> VertexAssigner::generateGoals(
    const GridGraph& graph,
    const std::vector<Vertex>& starts) {
    std::vector<Vertex> goals = {};

    goals.reserve(starts.size());
    for (const auto& vertex : starts) {
        goals.emplace_back(assignGoal(graph, vertex));
    }

    return goals;
}


Vertex VertexAssigner::assignGoal(const GridGraph& graph,
                                  const Vertex current) {
    MAPF_ASSERT(graph.exists(current));

    const bool marked = !graph.emitters().empty() && !graph.services().empty();
    const std::vector<Vertex>& cells
        = !marked
              ? graph.vertices()
              : (m_Generator() % 2 == 0 ? graph.emitters() : graph.services());
    MAPF_ASSERT(cells.size() > 1);

    Vertex goal = current;
    while (goal == current) {
        goal = cells[m_Generator() % cells.size()];
    }
    return goal;
}


void VertexAssigner::assignNewGoalsToFinishedAgents(
    const GridGraph& graph,
    const std::vector<Vertex>& positions,
    std::vector<Vertex>& goals) {
    MAPF_ASSERT(positions.size() == goals.size());
    for (Agent a = 0; a < positions.size(); ++a) {
        if (const Vertex current = positions[a]; current == goals[a]) {
            goals[a] = assignGoal(graph, current);
        }
    }
}


void VertexAssigner::shuffleFirstN(std::vector<Vertex>& vector,
                                   const std::size_t n) {
    MAPF_ASSERT(n <= vector.size());
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t swapOffset = m_Generator() % (vector.size() - i);
        std::swap(vector[i], vector[i + swapOffset]);
    }
}


}