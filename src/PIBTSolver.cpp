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

PIBTSolver::PIBTSolver(GridGraph graph,
                       const size_t agentCount,
                       const uint32_t seed)
    : m_Generator(seed),
      m_Graph(std::move(graph)),
      m_Agents(generateAgents(agentCount)),
      m_InitialPriorities(generatePriorities(agentCount)) {
    std::vector<Vertex> vertices = m_Graph.vertices();
    MAPF_ASSERT(vertices.size() >= agentCount);

    std::ranges::shuffle(vertices, m_Generator);

    m_Paths.reserve(agentCount);
    for (Agent a = 0; a < agentCount; ++a) {
        m_Paths.emplace_back(std::vector{vertices[a]});
    }

    vertices.resize(agentCount);
    m_Goals = std::move(vertices);
    for (const auto& a : m_Agents) {
        this->assignNewGoal(a);
    }
}


PIBTSolver::PIBTSolver(GridGraph graph,
                       const std::vector<Vertex>& starts,
                       std::vector<Vertex> goals,
                       const uint32_t seed)
    : m_Generator(seed),
      m_Graph(std::move(graph)),
      m_Agents(generateAgents(starts.size())),
      m_Goals(std::move(goals)),
      m_InitialPriorities(generatePriorities(starts.size())) {
    const uint32_t agentCount = starts.size();
    MAPF_ASSERT(m_Goals.size() == agentCount);

    m_Paths.reserve(agentCount);
    for (Agent a = 0; a < agentCount; ++a) {
        m_Paths.emplace_back(std::vector{starts[a]});
    }
}


const std::vector<std::vector<Vertex> >& PIBTSolver::paths() const {
    return m_Paths;
}


void PIBTSolver::planNext() {
    MAPF_ASSERT(m_OccupationTable.noOccupiedNow());
    MAPF_ASSERT(m_OccupationTable.noOccupiedNext());
    MAPF_ASSERT(std::ranges::all_of(m_Agents, [&](const Agent& a) {
        return m_Paths[a][m_Timestep] != m_Goals[a];
    }));

    for (const auto& a : m_Agents) {
        m_OccupationTable.occupyNow(m_Paths[a][m_Timestep], a);
    }

    for (const auto& a : m_Agents) {
        MAPF_ASSERT(m_Timestep < m_Paths[a].size());
        m_CurrentPriorities[a] = m_Paths[a][m_Timestep] == m_Goals[a]
                                     ? m_InitialPriorities[a]
                                     : m_CurrentPriorities[a] + 1.0;
    }

    std::ranges::sort(
        m_Agents,
        [&](const Agent& a, const Agent& b) {
            return m_CurrentPriorities[a] > m_CurrentPriorities[b];
        });

    for (const auto& a : m_Agents) {
        if (m_Timestep + 1 >= m_Paths[a].size()) {
            (void)this->pibt(a);
        }
    }

    MAPF_ASSERT(std::ranges::all_of(m_Agents, [&](const Agent& a) {
        return a ==
        m_OccupationTable.agentNextOccupying(m_Paths[a][m_Timestep + 1]);
    }));

    for (const auto& a : m_Agents) {
        m_OccupationTable.freeNow(m_Paths[a][m_Timestep]);
        m_OccupationTable.freeNext(m_Paths[a][m_Timestep + 1]);
    }
    MAPF_ASSERT(m_OccupationTable.noOccupiedNow());
    MAPF_ASSERT(m_OccupationTable.noOccupiedNext());

    ++m_Timestep;
}


uint64_t PIBTSolver::currentThroughput() const {
    uint64_t tasksFinished = 0;

    for (const auto& a : m_Agents) {
        MAPF_ASSERT(m_Paths[a].size() == m_Timestep + 1);
        const bool goalReached = m_Paths[a][m_Timestep] == m_Goals[a];

        tasksFinished += goalReached;
    }

    return tasksFinished;
}


void PIBTSolver::assignNewGoalsToFinishedAgents() {
    for (const auto& a : m_Agents) {
        if (m_Paths[a][m_Timestep] == m_Goals[a]) {
            assignNewGoal(a);
        }
    }
}

bool PIBTSolver::pibt(const Agent ai,
                      const std::optional<Agent> aj) {
    std::array<Vertex, 5> closedNeighbourhoodBuffer = {};
    const size_t closedNeighbourhoodSize
        = m_Graph.closedNeighbourhood(m_Paths[ai][m_Timestep],
                                      closedNeighbourhoodBuffer);

    const std::span<Vertex> closedNeighbourhood
        = std::span(closedNeighbourhoodBuffer).first(
            closedNeighbourhoodSize);

    std::ranges::sort(
        closedNeighbourhood,
        [&](const Vertex& a, const Vertex& b) {
            if (const Distance
                    da = m_DistanceTable.distance(a, m_Goals[ai]),
                    db = m_DistanceTable.distance(b, m_Goals[ai]);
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

        if (aj && m_Paths[*aj][m_Timestep] == v) {
            continue;
        }

        MAPF_ASSERT(m_Paths[ai].size() == m_Timestep + 1);
        m_Paths[ai].emplace_back(v);
        m_OccupationTable.occupyNext(v, ai);

        if (auto ak = m_OccupationTable.agentNowOccupying(v);
            ak && *ak != ai && m_Paths[*ak].size() <= m_Timestep + 1) {
            if (!this->pibt(*ak, ai)) {
                m_Paths[ai].pop_back();
                continue;
            }
        }

        return true;
    }

    MAPF_ASSERT(m_Paths[ai].size() == m_Timestep + 1);
    m_Paths[ai].emplace_back(m_Paths[ai][m_Timestep]);
    m_OccupationTable.occupyNext(m_Paths[ai][m_Timestep], ai);

    return false;
}

void PIBTSolver::assignNewGoal(const Agent a) {
    MAPF_ASSERT(a < m_Agents.size());
    MAPF_ASSERT(m_Paths[a].size() == m_Timestep + 1);
    MAPF_ASSERT(m_FreeVertices.size() > 1);

    std::size_t index = m_Generator() % (m_FreeVertices.size() - 1);
    index += m_FreeVertices[index] >= m_Paths[a][m_Timestep];

    m_Goals[a] = m_FreeVertices[index];
}


}