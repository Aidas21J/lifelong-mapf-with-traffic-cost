#include "PIBTSolver.hpp"

#include "AStarSolver.hpp"
#include "Assert.hpp"

#include <algorithm>
#include <random>
#include <ranges>

namespace mapf {
PIBTSolver::PIBTSolver(GridGraph graph,
                       const std::vector<Vertex>& starts,
                       const std::vector<Vertex>& goals)
    : m_Graph(std::move(graph)),
      m_Goals(goals) {
    const uint32_t agentCount = starts.size();
    MAPF_ASSERT(m_Goals.size() == agentCount);

    m_Agents.reserve(agentCount);
    m_InitialPriorities.reserve(agentCount);
    m_Paths.reserve(agentCount);

    for (Agent a = 0; a < agentCount; ++a) {
        const AgentPriority priority = static_cast<AgentPriority>(a)
                                       / static_cast<AgentPriority>(agentCount);

        m_Agents.emplace_back(a);
        m_Paths.emplace_back(std::vector{starts[a]});
        m_InitialPriorities.emplace_back(priority);
    }

    m_CurrentPriorities = m_InitialPriorities;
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
            return m_Paths[a][m_Timestep] == m_Goals[a];;
        });
}


void PIBTSolver::assignTasksForFinishedAgents() {
    const auto vertices = m_Graph.vertices();
    std::random_device rd;
    std::mt19937 gen(rd());

    for (const auto& a : m_Agents) {
        if (m_Paths[a][m_Timestep] != m_Goals[a]) {
            continue;
        }

        std::vector<Vertex> potentialGoals = {};
        potentialGoals.reserve(vertices.size());

        for (const auto& v : vertices) {
            if (std::ranges::find(m_Goals, v) == m_Goals.end()) {
                potentialGoals.emplace_back(v);
            }
        }

        std::uniform_int_distribution<std::size_t> dist(
            0,
            potentialGoals.size() - 1);

        m_Goals[a] = potentialGoals[dist(gen)];
    }
}


bool PIBTSolver::pibt(const Agent ai,
                      const std::optional<Agent> aj) {
    std::array<Neighbour, 4> neighbours = {};
    const size_t neighbourCount = m_Graph.neighbours(
        m_Paths[ai].back(), neighbours);

    std::array<Neighbour, 5> nextVertices = {};
    std::ranges::copy(neighbours, nextVertices.begin());
    nextVertices[neighbourCount] = Neighbour{m_Paths[ai][m_Timestep], 0};
    const size_t nextVerticesCount = neighbourCount + 1;

    std::sort(nextVertices.begin(),
              nextVertices.begin() + nextVerticesCount,
              [&](const Neighbour& a, const Neighbour& b) {
                  const auto d1
                      = AStarSolver::findShortestPath(
                          m_Graph, a.vertex, m_Goals[ai])
                      .size();
                  const auto d2
                      = AStarSolver::findShortestPath(
                          m_Graph,
                          b.vertex,
                          m_Goals[ai])
                      .size();
                  return d1 < d2;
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
    Vertex vertex,
    size_t timestep) const {
    return std::ranges::find_if(
        m_Agents,
        [&](const Agent& a) {
            return timestep < m_Paths[a].size()
                   && m_Paths[a][timestep] == vertex;
        });
}

}