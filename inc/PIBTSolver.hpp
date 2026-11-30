#pragma once

#include "DistanceTable.hpp"
#include "GridGraph.hpp"

#include <optional>
#include <random>

namespace mapf {

typedef uint32_t Agent;
typedef float AgentPriority;

class PIBTSolver {
public:
    PIBTSolver() = delete;

    PIBTSolver(GridGraph graph,
               size_t agentCount,
               uint32_t seed = std::random_device{}());

    PIBTSolver(GridGraph graph,
               const std::vector<Vertex>& starts,
               std::vector<Vertex> goals,
               uint32_t seed = std::random_device{}());

    [[nodiscard]] const std::vector<std::vector<Vertex> >& paths() const {
        return m_Paths;
    }

    void planNext();

    [[nodiscard]] bool allGoalsReached() const;

    [[nodiscard]] bool anyGoalsReached() const;

    void assignTasksForFinishedAgents();

    [[nodiscard]] uint64_t tasksFinished() const {
        uint64_t tasksFinished = 0;
        for (const auto& a : m_Agents) {
            tasksFinished
                += static_cast<uint64_t>(m_Paths[a].back() == m_Goals[a]);
        }
        return tasksFinished;
    }

private:
    [[nodiscard]] bool pibt(Agent ai, std::optional<Agent> aj = std::nullopt);

    [[nodiscard]] std::vector<Agent>::const_iterator findVertexConflict(
        Vertex vertex,
        size_t timestep) const;

private:
    size_t m_Timestep = 0;

    std::mt19937 m_Generator;

    GridGraph m_Graph;
    DistanceTable m_DistanceTable;

    std::vector<Agent> m_Agents;
    std::vector<Vertex> m_Goals;
    std::vector<std::vector<Vertex> > m_Paths;
    std::vector<AgentPriority> m_InitialPriorities, m_CurrentPriorities;
};

}