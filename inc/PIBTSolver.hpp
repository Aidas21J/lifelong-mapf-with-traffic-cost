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

    PIBTSolver(GridGraph graph, size_t agentCount);

    PIBTSolver(GridGraph graph, std::vector<AgentPriority> initialPriorities);

    [[nodiscard]] const std::vector<AgentPriority>& initialPriorities() const;

    [[nodiscard]] std::vector<Vertex> planNext(
        std::span<const Vertex> positions,
        std::span<const Vertex> goals,
        std::span<AgentPriority> priorities);

private:
    bool pibt(
        std::span<const Vertex> positions,
        std::span<const Vertex> goals,
        std::vector<Vertex>& next,
        Agent ai,
        std::optional<Agent> aj = std::nullopt);

private:
    const GridGraph m_Graph;
    DistanceTable m_DistanceTable{m_Graph};

    std::vector<Agent> m_Agents;
    const std::vector<AgentPriority> m_InitialPriorities;

    OccupationTable m_OccupationTable{m_Graph.vertexCount()};
};

}