#pragma once

#include "Distance.hpp"
#include "GridGraph.hpp"

#include <unordered_map>

namespace mapf {

class DistanceTable {
public:
    explicit DistanceTable(const GridGraph& graph);

    [[nodiscard]] const std::vector<Distance>& getTable(Vertex goal);

    [[nodiscard]] Distance distance(Vertex from, Vertex to);

    void clearCache();

private:
    const GridGraph& m_Graph;
    size_t m_VerticesCount;
    std::unordered_map<Vertex, std::vector<Vertex> > m_Cache;
    std::vector<Vertex> m_BfsQueue;
};

}