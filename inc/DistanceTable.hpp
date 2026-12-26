#pragma once

#include "Distance.hpp"
#include "GridGraph.hpp"

#include <unordered_map>

namespace mapf {

class DistanceTable {
public:
    explicit DistanceTable(const GridGraph& graph);

    [[nodiscard]] const std::vector<Distance>& getTable(Vertex goal) const;

    [[nodiscard]] Distance distance(Vertex from, Vertex to) const;

    void clearCache() const;

private:
    const GridGraph& m_Graph;

    mutable std::unordered_map<Vertex, std::vector<Distance> > m_Cache;
    mutable std::vector<Vertex> m_BfsQueue;
};

}