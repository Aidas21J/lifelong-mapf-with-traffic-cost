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
      m_CurrentPriorities(m_InitialPriorities) {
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
      m_CurrentPriorities(m_InitialPriorities) {
    const uint32_t agentCount = starts.size();
    MAPF_ASSERT(m_Goals.size() == agentCount);

    m_Paths.reserve(agentCount);
    for (Agent a = 0; a < agentCount; ++a) {
        m_Paths.emplace_back(std::vector{starts[a]});
    }
}

void PIBTSolver::planNext() {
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

    ++m_Timestep;
}

bool PIBTSolver::allGoalsReached() const {
    MAPF_ASSERT(
        std::ranges::all_of(
            m_Agents,
            [&](const Agent& a) {
                return m_Paths[a].size() == m_Timestep + 1;
            })
        );

    return std::ranges::all_of(
        m_Agents,
        [&](const Agent& a) {
            return m_Paths[a][m_Timestep] == m_Goals[a];
        });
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

bool PIBTSolver::pibt(const Agent ai,
                      const std::optional<Agent> aj) {
    std::array<Neighbour, 4> neighbours = {};
    const size_t neighbourCount = m_Graph.neighbours(
        m_Paths[ai].back(), neighbours);

    std::array<Neighbour, 5> nextVertices = {};
    std::ranges::copy(neighbours, nextVertices.begin());
    nextVertices[neighbourCount] = Neighbour{
        .vertex = m_Paths[ai][m_Timestep],
        .distance = 0,
    };
    const size_t nextVerticesCount = neighbourCount + 1;

    std::sort(nextVertices.begin(),
              nextVertices.begin() + nextVerticesCount,
              [&](const Neighbour& a, const Neighbour& b) {
                  return m_DistanceTable.aIsCloserToGoalThanB(
                      a.vertex, b.vertex, m_Goals[ai]);
              });

    for (uint32_t i = 0; i < nextVerticesCount; ++i) {
        const Vertex v = nextVertices[i].vertex;

        if (this->findVertexConflict(v, m_Timestep + 1) != m_Agents.end()) {
            continue;
        }

        if (aj && m_Paths[*aj][m_Timestep] == v) {
            continue;
        }

        MAPF_ASSERT(m_Paths[ai].size() == m_Timestep + 1);
        m_Paths[ai].emplace_back(v);

        if (auto ak = this->findVertexConflict(v, m_Timestep);
            ak != m_Agents.end() && m_Paths[*ak].size() <= m_Timestep + 1) {
            if (!this->pibt(*ak, ai)) {
                continue;
            }
        }

        return true;
    }

    MAPF_ASSERT(m_Paths[ai].size() == m_Timestep + 1);
    m_Paths[ai].emplace_back(m_Paths[ai][m_Timestep]);

    return false;
}

std::vector<Agent>::const_iterator PIBTSolver::findVertexConflict(
    const Vertex vertex,
    const size_t timestep) const {
    return std::ranges::find_if(
        m_Agents,
        [&](const Agent& a) {
            return timestep < m_Paths[a].size()
                   && m_Paths[a][timestep] == vertex;
        });
}

}