#pragma once

#include "Agent.hpp"
#include "AgentsState.hpp"
#include "Assert.hpp"
#include "GridGraph.hpp"
#include "OccupationTable.hpp"

#include <algorithm>
#include <optional>
#include <random>

namespace mapf {

template <typename H>
concept PIBTHeuristic =
    std::invocable<const H&, Agent, Vertex>
    && std::same_as<std::invoke_result_t<const H&, Agent, Vertex>, Distance>;

class PIBTSolver {
public:
    PIBTSolver(const GridGraph& graph, size_t agentCount);

    PIBTSolver(GridGraph&&, size_t) = delete;

    PIBTSolver(const GridGraph& graph,
               std::vector<AgentPriority> initialPriorities);

    PIBTSolver(GridGraph&&, std::vector<AgentPriority>) = delete;

    [[nodiscard]] const std::vector<AgentPriority>& initialPriorities() const;

    template <PIBTHeuristic H>
    [[nodiscard]] std::vector<Vertex> planNext(
        std::span<const Vertex> positions,
        std::span<const Vertex> goals,
        std::span<AgentPriority> priorities,
        const H& heuristic);

private:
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
    const std::vector<AgentPriority> m_InitialPriorities;

    OccupationTable m_OccupationTable{m_Graph.vertexCount()};
};

}


namespace mapf {

template <PIBTHeuristic H>
std::vector<Vertex> PIBTSolver::planNext(
    const std::span<const Vertex> positions,
    const std::span<const Vertex> goals,
    const std::span<AgentPriority> priorities,
    const H& heuristic) {
    MAPF_ASSERT(positions.size() == goals.size());
    MAPF_ASSERT(positions.size() == priorities.size());
    MAPF_ASSERT(positions.size() == m_Agents.size());
    MAPF_ASSERT(m_OccupationTable.noOccupiedNow());
    MAPF_ASSERT(m_OccupationTable.noOccupiedNext());
    MAPF_ASSERT(std::ranges::all_of(m_Agents, [&](const Agent& a) {
        return positions[a] != goals[a];
    }));

    std::vector next(positions.size(), NO_VERTEX);

    for (const auto& a : m_Agents) {
        m_OccupationTable.occupyNow(positions[a], a);
    }

    std::ranges::sort(
        m_Agents,
        std::greater{},
        [&](const Agent a) {
            return priorities[a];
        });

    for (const auto& a : m_Agents) {
        if (next[a] == NO_VERTEX) {
            [[maybe_unused]] const bool success
                = pibt(positions, next, heuristic, a);
            MAPF_ASSERT(success);
        }
    }

    MAPF_ASSERT(std::ranges::all_of(m_Agents, [&](const Agent& a) {
        return a == m_OccupationTable.agentNextOccupying(next[a]);
    }));

    for (const auto& a : m_Agents) {
        priorities[a] = next[a] == goals[a]
                            ? m_InitialPriorities[a]
                            : priorities[a] + 1.0;
    }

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