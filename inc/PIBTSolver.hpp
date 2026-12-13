#pragma once

#include "Agent.hpp"
#include "DistanceTable.hpp"
#include "VertexAssigner.hpp"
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
               VertexAssigner& vertexAssigner);

    PIBTSolver(GridGraph graph,
               const std::vector<Vertex>& starts,
               std::vector<Vertex> goals);


    [[nodiscard]] const std::vector<std::vector<Vertex> >& paths() const;

    void planNext();

    [[nodiscard]] uint64_t currentThroughput() const;

    void assignNewGoalsToFinishedAgents(VertexAssigner& assigner);

private:
    [[nodiscard]] bool pibt(Agent ai, std::optional<Agent> aj = std::nullopt);

private:
    size_t m_Timestep = 0;

    const GridGraph m_Graph;
    DistanceTable m_DistanceTable{m_Graph};

    std::vector<Agent> m_Agents;
    std::vector<Vertex> m_Goals;
    std::vector<std::vector<Vertex> > m_Paths;

    const std::vector<AgentPriority> m_InitialPriorities;
    std::vector<AgentPriority> m_CurrentPriorities = m_InitialPriorities;

    OccupationTable m_OccupationTable{m_Graph.vertexCount()};
};

}