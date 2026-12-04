#pragma once

#include "Agent.hpp"
#include "DistanceTable.hpp"
#include "GridGraph.hpp"
#include "OccupationTable.hpp"

#include <optional>
#include <random>

namespace mapf {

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

    [[nodiscard]] const std::vector<std::vector<Vertex> >& paths() const;

    void planNext();

    [[nodiscard]] uint64_t currentThroughput() const;

    void assignNewGoalsToFinishedAgents();

private:
    [[nodiscard]] bool pibt(Agent ai, std::optional<Agent> aj = std::nullopt);

    void assignNewGoal(Agent a);

private:
    size_t m_Timestep = 0;

    std::mt19937 m_Generator;

    const GridGraph m_Graph;
    const std::vector<Vertex> m_FreeVertices = m_Graph.vertices();
    DistanceTable m_DistanceTable{m_Graph};

    std::vector<Agent> m_Agents;
    std::vector<Vertex> m_Goals;
    std::vector<std::vector<Vertex> > m_Paths;

    const std::vector<AgentPriority> m_InitialPriorities;
    std::vector<AgentPriority> m_CurrentPriorities = m_InitialPriorities;

    OccupationTable m_OccupationTable{m_Graph.vertexCount()};
};

}