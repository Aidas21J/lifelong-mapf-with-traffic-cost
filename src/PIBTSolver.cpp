#include "PIBTSolver.hpp"

#include <ranges>

namespace mapf {

PIBTSolver::PIBTSolver(const GridGraph& graph, const size_t agentCount)
    : m_Graph(graph),
      m_Agents(agentCount) {
    std::iota(m_Agents.begin(), m_Agents.end(), 0);
}


std::vector<AgentPriority> PIBTSolver::indexOrderedPriorities(
    const size_t agentCount) {
    std::vector<AgentPriority> priorities(agentCount);
    std::iota(priorities.begin(), priorities.end(), 0.0);

    for (auto& p : priorities) {
        p /= static_cast<AgentPriority>(agentCount);
    }

    return priorities;
}

}