#include "PIBTSolver.hpp"

#include "Assert.hpp"

#include <algorithm>
#include <ranges>

namespace mapf {

namespace {

std::vector<Agent> generateAgents(const std::size_t agentCount) {
    std::vector<Agent> agents(agentCount);
    std::iota(agents.begin(), agents.end(), 0);

    return agents;
}

std::vector<AgentPriority> generatePriorities(const std::size_t agentCount) {
    std::vector<AgentPriority> priorities(agentCount);
    std::iota(priorities.begin(), priorities.end(), 0.0);

    for (auto& p : priorities) {
        p /= static_cast<AgentPriority>(agentCount);
    }

    return priorities;
}

}


PIBTSolver::PIBTSolver(const GridGraph& graph, const size_t agentCount)
    : PIBTSolver(graph, generatePriorities(agentCount)) {
}


PIBTSolver::PIBTSolver(
    const GridGraph& graph,
    std::vector<AgentPriority> initialPriorities)
    : m_Graph(graph),
      m_Agents(generateAgents(initialPriorities.size())),
      m_InitialPriorities(std::move(initialPriorities)) {
    MAPF_ASSERT(m_Agents.size() == m_InitialPriorities.size());

    MAPF_ASSERT(std::ranges::all_of(m_InitialPriorities, [&](const auto& p) {
        return 0 <= p && p < 1.0;
    }));

    MAPF_ASSERT(([](std::vector<AgentPriority> priorities) {
        std::ranges::sort(priorities);
        return std::ranges::adjacent_find(priorities) == priorities.end();
    }(m_InitialPriorities)));
}

const std::vector<AgentPriority>& PIBTSolver::initialPriorities() const {
    return m_InitialPriorities;
}

}