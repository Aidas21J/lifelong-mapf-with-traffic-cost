#pragma once

#include "Distance.hpp"

#include <array>
#include <cstdint>
#include <istream>
#include <span>
#include <vector>

namespace mapf {

typedef uint32_t Vertex;
constexpr Vertex NO_VERTEX = std::numeric_limits<Vertex>::max();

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

    [[nodiscard]] size_t vertexCount() const { return m_Grid.size(); }

    [[nodiscard]] bool exists(Vertex vertex) const noexcept;

    [[nodiscard]] VertexCoords coords(Vertex vertex) const;

    [[nodiscard]] Vertex vertex(VertexCoords coords) const;

    // TODO: change or remove Neighbour type.
    [[nodiscard]] size_t neighbours(
        Vertex vertex,
        std::array<Neighbour, 4>& neighbours) const;

    [[nodiscard]] std::span<Vertex> neighbourhood(
        Vertex vertex,
        std::array<Vertex, 4>& neighbourhood) const;

    [[nodiscard]] std::span<Vertex> closedNeighbourhood(
        Vertex vertex,
        std::array<Vertex, 5>& closedNeighbourhood) const;

    [[nodiscard]] static Distance manhattan(VertexCoords from, VertexCoords to);

    [[nodiscard]] const std::vector<Vertex>& vertices() const noexcept;

private:
    template <size_t N>
    size_t neighbours(
        Vertex vertex,
        std::array<Vertex, N>& neighbourhood) const;

private:
    enum class VertexType : uint8_t {
        FREE = 0,
        OCCUPIED,
    };

    static uint32_t parseHeight(std::istream& stream);

    static uint32_t parseWidth(std::istream& stream);

    static std::vector<VertexType> parseGrid(std::istream& stream,
                                             uint32_t width,
                                             uint32_t height);

    static std::vector<Vertex> generateVertices(
        const std::vector<VertexType>& grid);


    const uint32_t m_Height, m_Width;
    const std::vector<VertexType> m_Grid;

    const std::vector<Vertex> m_Vertices = generateVertices(m_Grid);
};

}