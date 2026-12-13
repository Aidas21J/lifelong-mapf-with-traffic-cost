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


PIBTSolver::PIBTSolver(GridGraph graph, const size_t agentCount)
    : PIBTSolver(std::move(graph), generatePriorities(agentCount)) {
}


PIBTSolver::PIBTSolver(
    GridGraph graph,
    std::vector<AgentPriority> initialPriorities)
    : m_Graph(std::move(graph)),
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

std::vector<Vertex> PIBTSolver::planNext(
    const std::span<const Vertex> positions,
    const std::span<const Vertex> goals,
    const std::span<AgentPriority> priorities) {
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
                = pibt(positions, goals, next, a);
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

bool PIBTSolver::pibt(const std::span<const Vertex> positions,
                      const std::span<const Vertex> goals,
                      std::vector<Vertex>& next,
                      const Agent ai,
                      const std::optional<Agent> aj) {
    std::array<Vertex, 5> closedNeighbourhoodBuffer = {};
    const std::span<Vertex> closedNeighbourhood
        = m_Graph.closedNeighbourhood(positions[ai],
                                      closedNeighbourhoodBuffer);

    std::ranges::sort(
        closedNeighbourhood,
        [&](const Vertex& a, const Vertex& b) {
            if (const Distance
                    da = m_DistanceTable.distance(a, goals[ai]),
                    db = m_DistanceTable.distance(b, goals[ai]);
                da != db) {
                return da < db;
            }

            if (const bool
                    oa = m_OccupationTable.occupiedNow(a),
                    ob = m_OccupationTable.occupiedNow(b);
                oa != ob) {
                return !oa;
            }

            return false;
        });

    for (const Vertex v : closedNeighbourhood) {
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
            if (!pibt(positions, goals, next, *ak, ai)) {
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