#pragma once
#include "GridGraph.hpp"

#include <cstdint>
#include <limits>
#include <unordered_map>

namespace mapf {

typedef uint32_t Distance;

class DistanceTable {
public:
    explicit DistanceTable(const GridGraph& graph);

    [[nodiscard]] const std::vector<Distance>& getTable(Vertex goal);

    [[nodiscard]] Distance getDistance(Vertex from, Vertex to);

    [[nodiscard]] bool aIsCloserToGoalThanB(Vertex a, Vertex b, Vertex goal);

    void clearCache();

private:
    static constexpr Distance INF = std::numeric_limits<Distance>::max();

    const GridGraph& m_Graph;
    size_t m_VerticesCount;
    std::unordered_map<Vertex, std::vector<Vertex> > m_Cache;
    std::vector<Vertex> m_BfsQueue;
};

}