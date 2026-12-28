#include "GuidePlanner.hpp"

namespace mapf {

GuidePlanner::GuidePlanner(const GridGraph& graph,
                           const std::size_t agentCount,
                           const std::mt19937_64::result_type seed)
    : m_Graph(graph),
      m_AgentSampler(agentCount, seed),
      m_Paths(agentCount),
      m_Heuristics(agentCount, GuideHeuristic(graph, {})) {
}


void GuidePlanner::update(const std::span<const Vertex> positions,
                          const std::span<const Vertex> goals) {
    MAPF_ASSERT(positions.size() == m_Paths.size());
    MAPF_ASSERT(goals.size() == m_Paths.size());

    std::vector<Agent> uninitialized;
    std::vector<Agent> goalChanged;
    for (Agent a = 0; a < m_Paths.size(); ++a) {
        if (m_Paths[a].empty()) {
            if (uninitialized.size() < INIT_PER_STEP) {
                uninitialized.emplace_back(a);
            }
        } else if (goals[a] != m_Goals[a]) {
            goalChanged.emplace_back(a);
        }
    }
    m_Goals.assign(goals.begin(), goals.end());

    findPaths(positions, uninitialized);
    replan(positions, goalChanged);

    if (std::ranges::none_of(m_Paths,
                             [](const auto& path) {
                                 return path.empty();
                             })) {
        pathRefinement(positions);
    }
}


std::pair<Distance, Distance> GuidePlanner::operator()(
    const Agent a,
    const Vertex v) const {
    if (m_Paths[a].empty()) {
        return {Distance::zero, m_Distances.distance(v, m_Goals[a])};
    }
    const auto [toPath, toGoal] = m_Heuristics[a](v);
    return {Distance::zero, toPath + toGoal};
}


void GuidePlanner::findPaths(const std::span<const Vertex> positions,
                             const std::span<const Agent> agents) {
    for (const Agent a : agents) {
        m_Paths[a] = m_Solver.shortestPath(
            m_Graph, positions[a], m_Goals[a],
            [this](const Vertex from, const Vertex to) {
                return edgeCost(from, to);
            },
            [this](const Vertex v, const Vertex target) {
                return TrafficCost{
                    .primary = Distance::zero,
                    .secondary = m_Distances.distance(v, target),
                };
            });
        MAPF_ASSERT(!m_Paths[a].empty());

        m_Flow.addPath(m_Paths[a]);

        m_Heuristics[a] = GuideHeuristic(m_Graph, m_Paths[a]);
        MAPF_ASSERT((m_Heuristics[a](m_Goals[a])
            == std::pair{Distance::zero, Distance::zero}));
    }
}


void GuidePlanner::replan(const std::span<const Vertex> positions,
                          const std::span<const Agent> agents) {
    for (const Agent a : agents) {
        m_Flow.removePath(m_Paths[a]);
    }
    findPaths(positions, agents);
}


void GuidePlanner::pathRefinement(const std::span<const Vertex> positions) {
    for (std::size_t n = 0; n < REFINE_ITERATIONS; ++n) {
        const auto agents = m_AgentSampler.pick(REFINE_AGENTS);

        const TrafficCost oldCost = totalCost();
        std::vector<std::vector<Vertex> > oldPaths;
        for (const Agent a : agents) {
            oldPaths.push_back(m_Paths[a]);
        }

        replan(positions, agents);

        if (totalCost() <= oldCost) {
            continue;
        }

        for (std::size_t i = 0; i < agents.size(); ++i) {
            const Agent a = agents[i];
            m_Flow.removePath(m_Paths[a]);
            m_Paths[a] = std::move(oldPaths[i]);
            m_Flow.addPath(m_Paths[a]);
            m_Heuristics[a] = GuideHeuristic(m_Graph, m_Paths[a]);
        }
        MAPF_ASSERT(totalCost() == oldCost);
    }
}


TrafficCost GuidePlanner::edgeCost(const Vertex from, const Vertex to) const {
    const Distance contraflow = (m_Flow.count(from, to) + Distance(1))
                                * m_Flow.count(to, from);
    const Distance vertex = FlowCounts::vertexCost(
        m_Flow.entering(to) + Distance(1));
    return TrafficCost{
        .primary = contraflow,
        .secondary = Distance(1) + vertex,
    };
}


TrafficCost GuidePlanner::totalCost() const {
    return TrafficCost{
        .primary = m_Flow.totalContraflow(),
        .secondary = m_Flow.totalLength() + m_Flow.totalVertexCost(),
    };
}

}