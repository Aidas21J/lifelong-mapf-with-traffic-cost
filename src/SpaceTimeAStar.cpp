#include "SpaceTimeAStar.hpp"

namespace mapf {

SpaceTimeAStar::SpaceTimeAStar(const std::size_t vertexCount,
                               const std::size_t window)
    : m_VertexCount(vertexCount),
      m_Window(window),
      m_Nodes((window + 1) * vertexCount) {
}


SpaceTimeAStar::Node& SpaceTimeAStar::node(const Vertex v,
                                           const std::size_t t) {
    return m_Nodes[t * m_VertexCount + v];
}


std::vector<Vertex> SpaceTimeAStar::extractPath(const Vertex last) {
    std::vector<Vertex> path(m_Window + 1);
    path[m_Window] = last;
    for (std::size_t t = m_Window; t > 0; --t) {
        path[t - 1] = node(path[t], t).parent;
    }
    return path;
}

}