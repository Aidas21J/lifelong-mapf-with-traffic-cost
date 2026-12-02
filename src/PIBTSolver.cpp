#include "PIBTSolver.hpp"

#include "Assert.hpp"

#include <algorithm>
#include <ranges>
#include <unordered_set>

namespace mapf {

namespace {

std::vector<Agent> generateAgents(const size_t agentCount) {
    std::vector<Agent> agents;
    agents.reserve(agentCount);
    for (Agent a = 0; a < agentCount; ++a) {
        agents.emplace_back(a);
    }

    return agents;
}


std::vector<AgentPriority> generatePriorities(const size_t agentCount) {
    std::vector<AgentPriority> priorities;
    priorities.reserve(agentCount);
    for (Agent a = 0; a < agentCount; ++a) {
        const AgentPriority priority = static_cast<AgentPriority>(a)
                                       / static_cast<AgentPriority>(agentCount);

        priorities.emplace_back(priority);
    }

    return priorities;
}

}


PIBTSolver::PIBTSolver(GridGraph graph,
                       const size_t agentCount,
                       const uint32_t seed)
    : m_Generator(seed),
      m_Graph(std::move(graph)),
      m_DistanceTable(m_Graph),
      m_Agents(generateAgents(agentCount)),
      m_InitialPriorities(generatePriorities(agentCount)),
      m_CurrentPriorities(m_InitialPriorities),
      m_OccupationTable(m_Graph.vertexCount()) {
    std::vector<Vertex> vertices = m_Graph.vertices();
    MAPF_ASSERT(vertices.size() >= agentCount);

    std::ranges::shuffle(vertices, m_Generator);
    m_Paths.reserve(agentCount);
    for (Agent a = 0; a < agentCount; ++a) {
        m_Paths.emplace_back(std::vector{vertices[a]});
    }

    std::ranges::shuffle(vertices, m_Generator);
    vertices.resize(agentCount);
    m_Goals = std::move(vertices);
}


PIBTSolver::PIBTSolver(GridGraph graph,
                       const std::vector<Vertex>& starts,
                       std::vector<Vertex> goals,
                       const uint32_t seed)
    : m_Generator(seed),
      m_Graph(std::move(graph)),
      m_DistanceTable(m_Graph),
      m_Agents(generateAgents(starts.size())),
      m_Goals(std::move(goals)),
      m_InitialPriorities(generatePriorities(starts.size())),
      m_CurrentPriorities(m_InitialPriorities),
      m_OccupationTable(m_Graph.vertexCount()) {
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
                                     : m_CurrentPriorities[a] + 1.f;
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
        m_OccupationTable.agentNextOccupying(m_Paths[a][m_Timestep + 1]) == a;
    }));

    for (const auto& a : m_Agents) {
        m_OccupationTable.freeNow(m_Paths[a][m_Timestep]);
        m_OccupationTable.freeNext(m_Paths[a][m_Timestep + 1]);
    }
    MAPF_ASSERT(m_OccupationTable.noOccupiedNow());
    MAPF_ASSERT(m_OccupationTable.noOccupiedNext());

    ++m_Timestep;
}


bool PIBTSolver::anyGoalsReached() const {
    MAPF_ASSERT(
        std::ranges::all_of(
            m_Agents,
            [&](const Agent& a) {
                return m_Paths[a].size() == m_Timestep + 1;
            })
        );

    return std::ranges::any_of(
        m_Agents,
        [&](const Agent& a) {
            return m_Paths[a][m_Timestep] == m_Goals[a];
        });
}


void PIBTSolver::assignTasksForFinishedAgents() {
    if (!this->anyGoalsReached()) {
        return;
    }

    const std::vector vertices = m_Graph.vertices();
    const std::size_t n = vertices.size();

    std::unordered_set activeGoals(m_Goals.begin(), m_Goals.end());

    for (const auto& a : m_Agents) {
        if (m_Paths[a][m_Timestep] != m_Goals[a]) {
            continue;
        }

        Vertex newGoal = m_Goals[a];
        bool found = false;

        for (uint16_t tries = 0; tries < 32; ++tries) {
            if (const Vertex candidate = vertices[m_Generator() % n];
                !activeGoals.contains(candidate)) {
                newGoal = candidate;
                found = true;
                break;
            }
        }

        if (!found) {
            std::vector<Vertex> potentialGoals;
            potentialGoals.reserve(n - activeGoals.size());
            for (const auto& v : vertices) {
                if (!activeGoals.contains(v)) {
                    potentialGoals.emplace_back(v);
                }
            }

            if (!potentialGoals.empty()) {
                newGoal = potentialGoals[m_Generator() % potentialGoals.size()];
            }
        }

        activeGoals.erase(m_Goals[a]);
        m_Goals[a] = newGoal;
        activeGoals.insert(newGoal);
    }
}


uint64_t PIBTSolver::tasksFinished() const {
    uint64_t tasksFinished = 0;
    for (const auto& a : m_Agents) {
        tasksFinished += static_cast<uint64_t>(m_Paths[a].back() == m_Goals[a]);
    }
    return tasksFinished;
}


bool PIBTSolver::pibt(const Agent ai,
                      const std::optional<Agent> aj) {
    std::array<Vertex, 5> closedNeighbourhoodBuffer = {};
    const size_t closedNeighbourhoodSize
        = m_Graph.closedNeighbourhood(m_Paths[ai][m_Timestep],
                                      closedNeighbourhoodBuffer);

    const std::span<Vertex> closedNeighbourhood
        = std::span(closedNeighbourhoodBuffer).first(closedNeighbourhoodSize);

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

}