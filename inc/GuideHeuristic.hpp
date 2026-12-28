#pragma once

#include "GridGraph.hpp"

#include <unordered_map>

namespace mapf {

class GuideHeuristic {
public:
    GuideHeuristic(const GridGraph& graph, std::span<const Vertex> revPath);

    [[nodiscard]] std::pair<Distance, Distance> operator()(Vertex v) const;

private:
    void expandLayer() const;

private:
    const GridGraph* m_Graph;

    mutable std::unordered_map<Vertex, std::pair<Distance, Distance> > m_Scores;
    mutable std::vector<Vertex> m_Frontier;
};

}