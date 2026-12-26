#include "GridGraph.hpp"

#include "Assert.hpp"
#include "Distance.hpp"

#include <algorithm>

namespace mapf {


GridGraph::GridGraph(std::istream& graphStream)
    : m_Height(parseHeight(graphStream)),
      m_Width(parseWidth(graphStream)),
      m_Grid(parseGrid(graphStream, m_Width, m_Height)) {
    MAPF_ASSERT(m_Width <= 10'000);
    MAPF_ASSERT(m_Height <= 10'000);
    MAPF_ASSERT(m_Grid.size() == m_Width * m_Height);
}


bool GridGraph::exists(const Vertex vertex) const noexcept {
    return vertex < m_Grid.size() && m_Grid[vertex] == VertexType::FREE;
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
    MAPF_ASSERT(m_Grid[vertex] == VertexType::FREE);

    const auto [x, y] = this->coords(vertex);
    size_t neighbourCount = 0;

    if (x > 0 && m_Grid[vertex - 1] == VertexType::FREE) {
        neighbours[neighbourCount++] = Neighbour{
            .vertex = vertex - 1,
            .distance = 1,
        };
    }

    if (y > 0 && m_Grid[vertex - m_Width] == VertexType::FREE) {
        neighbours[neighbourCount++] = Neighbour{
            .vertex = vertex - m_Width,
            .distance = 1,
        };
    }

    if (x + 1 < m_Width && m_Grid[vertex + 1] == VertexType::FREE) {
        neighbours[neighbourCount++] = Neighbour{
            .vertex = vertex + 1,
            .distance = 1,
        };
    }

    if (y + 1 < m_Height && m_Grid[vertex + m_Width] == VertexType::FREE) {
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
    return Distance(
        (from.x < to.x ? to.x - from.x : from.x - to.x)
        + (from.y < to.y ? to.y - from.y : from.y - to.y));
}


const std::vector<Vertex>& GridGraph::vertices() const noexcept {
    return m_Vertices;
}


uint32_t GridGraph::parseHeight(std::istream& stream) {
    std::string keyword;
    uint32_t height = 0;

    stream >> keyword;
    MAPF_ASSERT(keyword == "type");
    stream >> keyword;
    MAPF_ASSERT(keyword == "octile");

    stream >> keyword;
    MAPF_ASSERT(keyword == "height");
    stream >> height;

    return height;
}


uint32_t GridGraph::parseWidth(std::istream& stream) {
    std::string keyword;
    uint32_t width = 0;

    stream >> keyword;
    MAPF_ASSERT(keyword == "width");
    stream >> width;

    return width;
}

std::vector<GridGraph::VertexType> GridGraph::parseGrid(
    std::istream& stream,
    const uint32_t width,
    const uint32_t height) {
    std::string keyword;

    stream >> keyword;
    MAPF_ASSERT(keyword == "map");

    std::vector<VertexType> grid;
    grid.reserve(width * height);
    std::string line;
    while (std::getline(stream, line)) {
        if (line.empty()) {
            continue;
        }
        MAPF_ASSERT(line.length() == width);

        for (const auto& vertexChar : line) {
            switch (vertexChar) {
            case '.':
            case 'G':
            case 'S':
            case 'E':
                grid.emplace_back(VertexType::FREE);
                break;
            case '@':
            case 'O':
            case 'T':
            case 'W':
                grid.emplace_back(VertexType::OCCUPIED);
                break;
            default:
                MAPF_ASSERT(false);
            }
        }
    }

    return grid;
}


std::vector<Vertex> GridGraph::generateVertices(
    const std::vector<VertexType>& grid) {
    std::vector<Vertex> vertices = {};

    vertices.reserve(grid.size());
    for (Vertex v = 0; v < grid.size(); ++v) {
        if (grid[v] == VertexType::FREE) {
            vertices.emplace_back(v);
        }
    }
    vertices.shrink_to_fit();

    return vertices;
}


template <size_t N>
size_t GridGraph::neighbours(
    const Vertex vertex,
    std::array<Vertex, N>& neighbourhood) const {
    static_assert(4 <= N && N <= 5, "unexpected neighbourhood buffer size");
    MAPF_ASSERT(vertex < m_Width * m_Height);
    MAPF_ASSERT(m_Grid[vertex] == VertexType::FREE);

    const auto [x, y] = this->coords(vertex);
    size_t neighbourhoodSize = 0;

    if (x > 0 && m_Grid[vertex - 1] == VertexType::FREE) {
        neighbourhood[neighbourhoodSize++] = vertex - 1;
    }

    if (y > 0 && m_Grid[vertex - m_Width] == VertexType::FREE) {
        neighbourhood[neighbourhoodSize++] = vertex - m_Width;
    }

    if (x + 1 < m_Width && m_Grid[vertex + 1] == VertexType::FREE) {
        neighbourhood[neighbourhoodSize++] = vertex + 1;
    }

    if (y + 1 < m_Height && m_Grid[vertex + m_Width] == VertexType::FREE) {
        neighbourhood[neighbourhoodSize++] = vertex + m_Width;
    }

    return neighbourhoodSize;
}

}