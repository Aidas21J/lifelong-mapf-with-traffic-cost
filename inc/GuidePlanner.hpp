#pragma once

#include "AStarSolver.hpp"
#include "Agent.hpp"
#include "AgentSampler.hpp"
#include "DistanceTable.hpp"
#include "FlowCounts.hpp"
#include "GridGraph.hpp"
#include "GuideHeuristic.hpp"
#include "TrafficCost.hpp"

namespace mapf {

class GuidePlanner {
public:
    GuidePlanner(
        const GridGraph& graph,
        std::size_t agentCount,
        std::mt19937_64::result_type seed = std::random_device{}());

    void update(std::span<const Vertex> positions,
                std::span<const Vertex> goals);

    std::pair<Distance, Distance> operator()(Agent a, Vertex v) const;

private:
    void findPaths(std::span<const Vertex> positions,
                   std::span<const Agent> agents);

    void replan(std::span<const Vertex> positions,
                std::span<const Agent> agents);

    void pathRefinement(std::span<const Vertex> positions);

    [[nodiscard]] TrafficCost edgeCost(Vertex from, Vertex to) const;

    [[nodiscard]] TrafficCost totalCost() const;

private:
    static constexpr std::size_t INIT_PER_STEP = 100;
    static constexpr std::size_t REFINE_ITERATIONS = 10;
    static constexpr std::size_t REFINE_AGENTS = 10;

    const GridGraph& m_Graph;
    const DistanceTable m_Distances{m_Graph};

    mutable AStarSolver<TrafficCost> m_Solver;

    FlowCounts m_Flow{m_Graph.vertexCount()};
    AgentSampler m_AgentSampler;

    std::vector<Vertex> m_Goals;
    std::vector<std::vector<Vertex> > m_Paths;
    std::vector<GuideHeuristic> m_Heuristics;
};

}