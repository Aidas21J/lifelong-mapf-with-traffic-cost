#include "GridGraph.hpp"

#include "Assert.hpp"
#include "Distance.hpp"

#include <algorithm>

namespace mapf {

GridGraph::GridGraph(std::istream& graphStream)
    : m_Width(0),
      m_Height(0),
      m_Vertices(std::vector<VertexType>()) {
    std::string keyword;

    graphStream >> keyword;
    MAPF_ASSERT(keyword == "type");
    graphStream >> keyword;
    MAPF_ASSERT(keyword == "octile");

    graphStream >> keyword;
    MAPF_ASSERT(keyword == "height");
    graphStream >> m_Height;

    graphStream >> keyword;
    MAPF_ASSERT(keyword == "width");
    graphStream >> m_Width;

    graphStream >> keyword;
    MAPF_ASSERT(keyword == "map");

    m_Vertices.reserve(m_Width * m_Height);
    std::string line;
    while (std::getline(graphStream, line)) {
        if (line.empty()) {
            continue;
        }
        MAPF_ASSERT(line.length() == m_Width);

        for (const auto& vertexChar : line) {
            switch (vertexChar) {
            case '.':
            case 'G':
            case 'S':
            case 'E':
                m_Vertices.emplace_back(VertexType::FREE);
                break;
            case '@':
            case 'O':
            case 'T':
            case 'W':
                m_Vertices.emplace_back(VertexType::OCCUPIED);
                break;
            default:
                MAPF_ASSERT(false);
            }
        }
    }

    MAPF_ASSERT(m_Width <= 10'000);
    MAPF_ASSERT(m_Height <= 10'000);
    MAPF_ASSERT(m_Vertices.size() == m_Width * m_Height);
}


VertexCoords GridGraph::coords(const Vertex vertex) const {
    MAPF_ASSERT(m_Width > 0);

    return VertexCoords{
        .x = vertex % m_Width,
        .y = vertex / m_Width,
    };
}


Vertex GridGraph::vertex(const VertexCoords coords) const {
    MAPF_ASSERT(coords.x < m_Width);
    MAPF_ASSERT(coords.y < m_Height);

    return coords.y * m_Width + coords.x;
}


size_t GridGraph::neighbours(
    const Vertex vertex,
    std::array<Neighbour, 4>& neighbours) const {
    MAPF_ASSERT(vertex < m_Width * m_Height);
    MAPF_ASSERT(m_Vertices[vertex] == VertexType::FREE);

    const auto [x, y] = this->coords(vertex);
    size_t neighbourCount = 0;

    if (x > 0 && m_Vertices[vertex - 1] == VertexType::FREE) {
        neighbours[neighbourCount++] = Neighbour{
            .vertex = vertex - 1,
            .distance = 1,
        };
    }

    if (y > 0 && m_Vertices[vertex - m_Width] == VertexType::FREE) {
        neighbours[neighbourCount++] = Neighbour{
            .vertex = vertex - m_Width,
            .distance = 1,
        };
    }

    if (x + 1 < m_Width && m_Vertices[vertex + 1] == VertexType::FREE) {
        neighbours[neighbourCount++] = Neighbour{
            .vertex = vertex + 1,
            .distance = 1,
        };
    }

    if (y + 1 < m_Height && m_Vertices[vertex + m_Width] == VertexType::FREE) {
        neighbours[neighbourCount++] = Neighbour{
            .vertex = vertex + m_Width,
            .distance = 1,
        };
    }

    return neighbourCount;
}


std::span<Vertex> GridGraph::neighbourhood(
    const Vertex vertex,
    std::array<Vertex, 4>& neighbourhood) const {
    const size_t neighbourhoodSize = neighbours(vertex, neighbourhood);

    return std::span(neighbourhood).first(neighbourhoodSize);
}


std::span<Vertex> GridGraph::closedNeighbourhood(
    const Vertex vertex,
    std::array<Vertex, 5>& closedNeighbourhood) const {
    size_t closedNeighbourhoodSize = neighbours(vertex, closedNeighbourhood);
    closedNeighbourhood[closedNeighbourhoodSize++] = vertex;

    return std::span(closedNeighbourhood).first(closedNeighbourhoodSize);
}


Distance GridGraph::manhattan(const VertexCoords from, const VertexCoords to) {
    return (from.x < to.x ? to.x - from.x : from.x - to.x)
           + (from.y < to.y ? to.y - from.y : from.y - to.y);
}


std::vector<Vertex> GridGraph::vertices() const {
    std::vector<Vertex> vertices = {};
    vertices.reserve(m_Vertices.size());

    for (Vertex v = 0; v < m_Vertices.size(); ++v) {
        if (m_Vertices[v] == VertexType::FREE) {
            vertices.emplace_back(v);
        }
    }

    return vertices;
}


template <size_t N>
size_t GridGraph::neighbours(
    const Vertex vertex,
    std::array<Vertex, N>& neighbourhood) const {
    static_assert(4 <= N && N <= 5, "unexpected neighbourhood buffer size");
    MAPF_ASSERT(vertex < m_Width * m_Height);
    MAPF_ASSERT(m_Vertices[vertex] == VertexType::FREE);

    const auto [x, y] = this->coords(vertex);
    size_t neighbourhoodSize = 0;

    if (x > 0 && m_Vertices[vertex - 1] == VertexType::FREE) {
        neighbourhood[neighbourhoodSize++] = vertex - 1;
    }

    if (y > 0 && m_Vertices[vertex - m_Width] == VertexType::FREE) {
        neighbourhood[neighbourhoodSize++] = vertex - m_Width;
    }

    if (x + 1 < m_Width && m_Vertices[vertex + 1] == VertexType::FREE) {
        neighbourhood[neighbourhoodSize++] = vertex + 1;
    }

    if (y + 1 < m_Height && m_Vertices[vertex + m_Width] == VertexType::FREE) {
        neighbourhood[neighbourhoodSize++] = vertex + m_Width;
    }

    return neighbourhoodSize;
}

}