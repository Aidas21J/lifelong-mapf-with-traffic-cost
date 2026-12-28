#pragma once

#include "Agent.hpp"
#include "AgentsState.hpp"
#include "Assert.hpp"
#include "GridGraph.hpp"
#include "GuidePlanner.hpp"
#include "OccupationTable.hpp"
#include "VertexAssigner.hpp"

#include <algorithm>
#include <optional>

namespace mapf {

template <typename H>
concept PIBTHeuristic = std::invocable<const H&, Agent, Vertex>;

class PIBTSolver {
public:
    PIBTSolver(const GridGraph& graph, size_t agentCount);

    PIBTSolver(GridGraph&&, size_t) = delete;

    static std::vector<AgentPriority> indexOrderedPriorities(size_t agentCount);

    template <PIBTHeuristic H>
    void step(AgentsState& state,
              std::span<const AgentPriority> basePriorities,
              const H& heuristic,
              VertexAssigner& vertexAssigner);

    void guidedStep(AgentsState& state,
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

private:
    template <PIBTHeuristic H>
    [[nodiscard]] std::vector<Vertex> planNext(
        std::span<const Vertex> positions,
        const H& heuristic);

    template <PIBTHeuristic H>
    bool pibt(
        std::span<const Vertex> positions,
        std::vector<Vertex>& next,
        const H& heuristic,
        Agent ai,
        std::optional<Agent> aj = std::nullopt);

private:
    const GridGraph& m_Graph;

    std::vector<Agent> m_Agents;

    OccupationTable m_OccupationTable{m_Graph.vertexCount()};
};

}


namespace mapf {

template <PIBTHeuristic H>
void PIBTSolver::step(AgentsState& state,
                      const std::span<const AgentPriority> basePriorities,
                      const H& heuristic,
                      VertexAssigner& vertexAssigner) {
    for (const auto& a : m_Agents) {
        state.priorities[a] = state.positions[a] == state.goals[a]
                                  ? basePriorities[a]
                                  : state.priorities[a] + 1.0;
    }

    vertexAssigner.assignNewGoalsToFinishedAgents(m_Graph,
                                                  state.positions,
                                                  state.goals);

    std::ranges::sort(
        m_Agents,
        std::greater{},
        [&](const Agent a) {
            return std::pair{state.priorities[a], a};
        });

    state.positions = planNext(state.positions, heuristic);
}


template <PIBTHeuristic H>
std::vector<Vertex> PIBTSolver::planNext(
    const std::span<const Vertex> positions,
    const H& heuristic) {
    MAPF_ASSERT(positions.size() == m_Agents.size());
    MAPF_ASSERT(m_OccupationTable.noOccupiedNow());
    MAPF_ASSERT(m_OccupationTable.noOccupiedNext());

    std::vector next(positions.size(), NO_VERTEX);

    for (const auto& a : m_Agents) {
        m_OccupationTable.occupyNow(positions[a], a);
    }

    for (const auto& a : m_Agents) {
        if (next[a] == NO_VERTEX) {
            pibt(positions, next, heuristic, a);
        }
    }

    MAPF_ASSERT(std::ranges::all_of(m_Agents, [&](const Agent& a) {
        return a == m_OccupationTable.agentNextOccupying(next[a]);
    }));

    for (const auto& a : m_Agents) {
        m_OccupationTable.freeNow(positions[a]);
        m_OccupationTable.freeNext(next[a]);
    }
    MAPF_ASSERT(m_OccupationTable.noOccupiedNow());
    MAPF_ASSERT(m_OccupationTable.noOccupiedNext());

    return next;
}


template <PIBTHeuristic H>
bool PIBTSolver::pibt(const std::span<const Vertex> positions,
                      std::vector<Vertex>& next,
                      const H& heuristic,
                      const Agent ai,
                      const std::optional<Agent> aj) {
    std::array<Vertex, 5> candidatesBuffer = {};
    const std::span<Vertex> candidates
        = m_Graph.closedNeighbourhood(positions[ai], candidatesBuffer);

    std::ranges::sort(candidates, std::less{}, [&](Vertex v) {
        return std::pair{
            heuristic(ai, v),
            m_OccupationTable.occupiedNow(v)
        };
    });

    for (const Vertex v : candidates) {
        if (m_OccupationTable.occupiedNext(v)) {
            continue;
        }

        if (aj && positions[*aj] == v) {
            continue;
        }

        next[ai] = v;
        m_OccupationTable.occupyNext(v, ai);

        if (auto ak = m_OccupationTable.agentNowOccupying(v);
            ak && *ak != ai && next[*ak] == NO_VERTEX) {
            if (!pibt(positions, next, heuristic, *ak, ai)) {
                continue;
            }
        }

        return true;
    }

    next[ai] = positions[ai];
    m_OccupationTable.occupyNext(positions[ai], ai);

    return false;
}

}