#pragma once

#include <array>
#include <cstdint>
#include <istream>
#include <vector>

namespace mapf {

typedef uint32_t Vertex;

struct VertexCoords {
    uint32_t x, y;
};

struct Neighbour {
    Vertex vertex;
    uint64_t distance;
};

class GridGraph {
public:
    GridGraph() = delete;

    explicit GridGraph(std::istream& graphStream);

    [[nodiscard]] const uint32_t& width() const { return m_Width; }
    [[nodiscard]] const uint32_t& height() const { return m_Height; }

    [[nodiscard]] size_t vertexCount() const { return m_Vertices.size(); }

    [[nodiscard]] VertexCoords coords(Vertex vertex) const;

    [[nodiscard]] Vertex vertex(VertexCoords coords) const;

    // TODO: change or remove Neighbour type.
    [[nodiscard]] size_t neighbours(
        Vertex vertex,
        std::array<Neighbour, 4>& neighbours) const;

    [[nodiscard]] size_t closedNeighbourhood(
        Vertex vertex,
        std::array<Vertex, 5>& closedNeighbourhood) const;

    [[nodiscard]] static uint32_t heuristic(VertexCoords from, VertexCoords to);

    [[nodiscard]] std::vector<Vertex> vertices() const;

private:
    enum class VertexType : uint8_t {
        FREE = 0,
        OCCUPIED,
    };

    uint32_t m_Width, m_Height;
    std::vector<VertexType> m_Vertices;
};

}