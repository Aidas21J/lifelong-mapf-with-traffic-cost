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


void PIBTSolver::guidedStep(AgentsState& state,
                            const std::span<const AgentPriority> basePriorities,
                            GuidePlanner& guide,
                            VertexAssigner& vertexAssigner) {
    for (const Agent a : m_Agents) {
        if (state.positions[a] == state.goals[a]) {
            state.goals[a] = vertexAssigner.assignGoal(
                m_Graph, state.positions[a]);
            state.priorities[a] = basePriorities[a];
        } else {
            state.priorities[a] += 1.0;
        }
    }

    guide.update(state.positions, state.goals);

    std::ranges::sort(m_Agents, std::greater{}, [&](const Agent a) {
        return std::pair{state.priorities[a], a};
    });
    state.positions = planNext(state.positions, guide);
}

}