#pragma once

#include "Agent.hpp"
#include "AgentsState.hpp"
#include "GridGraph.hpp"
#include "GuidePlanner.hpp"
#include "PIBTSolver.hpp"
#include "ReservationTable.hpp"
#include "SpaceTimeAStar.hpp"
#include "VertexAssigner.hpp"


namespace mapf {

class WHCASolver {
public:
    WHCASolver(const GridGraph& graph,
               std::size_t agentCount,
               std::size_t window,
               std::size_t replanEvery,
               bool usePibt = true);

    WHCASolver(GridGraph&&,
               std::size_t,
               std::size_t,
               std::size_t,
               bool = true) = delete;

    template <PIBTHeuristic H>
    void step(AgentsState& state,
              std::span<const AgentPriority> basePriorities,
              const H& heuristic,
              VertexAssigner& vertexAssigner);

    void guidedStep(AgentsState& state,
                    std::span<const AgentPriority> basePriorities,
                    GuidePlanner& guide,
                    VertexAssigner& vertexAssigner);

    [[nodiscard]] double failureRate() const;

    void resetFailureRate();

private:
    void updateGoals(AgentsState& state,
                     std::span<const AgentPriority> basePriorities,
                     VertexAssigner& vertexAssigner) const;

    template <PIBTHeuristic H>
    [[nodiscard]] std::vector<Vertex> planNext(const AgentsState& state,
                                               const H& heuristic);

    template <PIBTHeuristic H>
    void planWindow(const AgentsState& state, const H& heuristic);

    [[nodiscard]] std::vector<Vertex> followPlans(
        std::span<const Vertex> positions) const;

    [[nodiscard]] bool isOffPlan(Agent a, Vertex v) const;

private:
    const GridGraph& m_Graph;
    std::size_t m_ReplanEvery;
    bool m_UsePibt;

    PIBTSolver m_Pibt;
    SpaceTimeAStar m_AStar;
    ReservationTable m_Reservations;

    std::vector<std::vector<Vertex> > m_Plans;
    std::size_t m_Step = m_ReplanEvery;

    std::size_t m_Searches = 0;
    std::size_t m_FailedSearches = 0;
};

}


namespace mapf {

template <PIBTHeuristic H>
void WHCASolver::step(AgentsState& state,
                      const std::span<const AgentPriority> basePriorities,
                      const H& heuristic,
                      VertexAssigner& vertexAssigner) {
    updateGoals(state, basePriorities, vertexAssigner);
    state.positions = planNext(state, heuristic);
}


template <PIBTHeuristic H>
std::vector<Vertex> WHCASolver::planNext(const AgentsState& state,
                                         const H& heuristic) {
    if (m_Step == m_ReplanEvery) {
        planWindow(state, heuristic);
        m_Step = 0;
    }
    ++m_Step;

    const auto preference = [&](const Agent a, const Vertex v) {
        return std::pair{isOffPlan(a, v), heuristic(a, v)};
    };
    std::vector<Vertex> next = m_UsePibt
                                   ? m_Pibt.plan(state, preference)
                                   : followPlans(state.positions);

    for (Agent a = 0; a < next.size(); ++a) {
        if (isOffPlan(a, next[a])) {
            m_Step = m_ReplanEvery;
            break;
        }
    }
    return next;
}


template <PIBTHeuristic H>
void WHCASolver::planWindow(const AgentsState& state, const H& heuristic) {
    std::vector<Agent> order(m_Plans.size());
    std::iota(order.begin(), order.end(), 0);
    std::ranges::sort(order, std::greater{}, [&](const Agent a) {
        return std::pair{state.priorities[a], a};
    });

    m_Reservations.clear();
    for (const Agent a : order) {
        m_Plans[a] = m_AStar.findPath(m_Graph,
                                      m_Reservations,
                                      state.positions[a],
                                      state.goals[a],
                                      [&](const Vertex v) {
                                          return heuristic(a, v);
                                      });

        m_Reservations.reserve(m_Plans[a], a);
        ++m_Searches;
        m_FailedSearches += m_Plans[a].empty();
    }
}

}