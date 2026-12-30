#include "WHCASolver.hpp"

namespace mapf {

WHCASolver::WHCASolver(const GridGraph& graph,
                       const std::size_t agentCount,
                       const std::size_t window,
                       const std::size_t replanEvery,
                       const bool usePibt)
    : m_Graph(graph),
      m_ReplanEvery(replanEvery),
      m_UsePibt(usePibt),
      m_Pibt(graph, agentCount),
      m_AStar(graph.vertexCount(), window),
      m_Reservations(graph.vertexCount(), window),
      m_Plans(agentCount) {
    MAPF_ASSERT(0 < replanEvery && replanEvery <= window);
}


void WHCASolver::guidedStep(AgentsState& state,
                            const std::span<const AgentPriority> basePriorities,
                            GuidePlanner& guide,
                            VertexAssigner& vertexAssigner) {
    updateGoals(state, basePriorities, vertexAssigner);
    guide.update(state.positions, state.goals);
    state.positions = planNext(state, guide);
}


double WHCASolver::failureRate() const {
    return m_Searches == 0
               ? 0.0
               : static_cast<double>(m_FailedSearches)
                 / static_cast<double>(m_Searches);
}


void WHCASolver::resetFailureRate() {
    m_Searches = 0;
    m_FailedSearches = 0;
}


void WHCASolver::updateGoals(
    AgentsState& state,
    const std::span<const AgentPriority> basePriorities,
    VertexAssigner& vertexAssigner) const {
    for (Agent a = 0; a < state.positions.size(); ++a) {
        if (state.positions[a] == state.goals[a]) {
            state.goals[a] = vertexAssigner.assignGoal(
                m_Graph, state.positions[a]);
            state.priorities[a] = basePriorities[a];
        } else {
            state.priorities[a] += 1.0;
        }
    }
}


std::vector<Vertex> WHCASolver::followPlans(
    const std::span<const Vertex> positions) const {
    constexpr Agent NO_AGENT = std::numeric_limits<Agent>::max();

    std::vector<Vertex> next(positions.size());
    std::vector<Agent> waiting;
    std::vector<Agent> entering(m_Graph.vertexCount(), NO_AGENT);

    for (Agent a = 0; a < positions.size(); ++a) {
        next[a] = m_Plans[a].empty() ? positions[a] : m_Plans[a][m_Step];
        if (next[a] == positions[a]) {
            waiting.push_back(a);
        } else {
            entering[next[a]] = a;
        }
    }

    while (!waiting.empty()) {
        const Vertex blocked = positions[waiting.back()];
        waiting.pop_back();

        if (const Agent a = entering[blocked]; a != NO_AGENT) {
            next[a] = positions[a];
            waiting.push_back(a);
            entering[blocked] = NO_AGENT;
        }
    }
    return next;
}


bool WHCASolver::isOffPlan(const Agent a, const Vertex v) const {
    return m_Plans[a].empty() || m_Plans[a][m_Step] != v;
}

}