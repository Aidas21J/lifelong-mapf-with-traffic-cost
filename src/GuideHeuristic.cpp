#include "GuideHeuristic.hpp"

namespace mapf {

GuideHeuristic::GuideHeuristic(const GridGraph& graph,
                               const std::span<const Vertex> path)
    : m_Graph(&graph),
      m_Frontier(path.begin(), path.end()) {
    for (size_t i = 0; i < path.size(); ++i) {
        m_Scores.emplace(
            path[i],
            std::pair{Distance::zero,
                      static_cast<Distance>(path.size() - 1 - i)});
    }
}


std::pair<Distance, Distance> GuideHeuristic::operator()(const Vertex v) const {
    auto it = m_Scores.find(v);
    while (it == m_Scores.end() && !m_Frontier.empty()) {
        expandLayer();
        it = m_Scores.find(v);
    }
    return it == m_Scores.end()
               ? std::pair{Distance::inf, Distance::inf}
               : it->second;
}


void GuideHeuristic::expandLayer() const {
    std::vector<Vertex> next;
    for (const Vertex v : m_Frontier) {
        const auto [toPath, toGoal] = m_Scores.at(v);
        const std::pair score{toPath + Distance{1}, toGoal};
        for (std::array<Vertex, 4> buffer = {};
             const Vertex u : m_Graph->neighbourhood(v, buffer)) {
            if (const auto [it, inserted] = m_Scores.try_emplace(u, score);
                inserted) {
                next.push_back(u);
            } else if (score < it->second) {
                it->second = score;
            }
        }
    }
    m_Frontier = std::move(next);
}

}