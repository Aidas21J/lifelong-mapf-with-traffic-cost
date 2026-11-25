#pragma once

#include "Assert.hpp"

#include <array>
#include <cstdint>
#include <istream>
#include <vector>

namespace mapf {

class GridGraph {
public:
    GridGraph() = delete;

    GridGraph(std::istream& graphStream);

    [[nodiscard]] const size_t& width() const { return m_Width; }
    [[nodiscard]] const size_t& height() const { return m_Height; }

    struct Vertex {
        size_t x, y;
    };

    [[nodiscard]] Vertex vertex(const size_t id) const {
        MAPF_ASSERT(m_Width > 0);

        return Vertex{
            .x = id % m_Width,
            .y = id / m_Width,
        };
    }

    struct Neighbour {
        size_t id;
        size_t distance;
    };

    [[nodiscard]] size_t neighbours(
        size_t id,
        std::array<Neighbour, 4>& neighbours) const {
        const Vertex vertex = this->vertex(id);
        size_t neighbourCount = 0;

        if (vertex.x > 0
            && m_Vertices[id - 1] == VertexType::FREE) {
            neighbours[neighbourCount++] = Neighbour{
                .id = id - 1,
                .distance = 1,
            };
        }

        if (vertex.y > 0
            && m_Vertices[id - m_Width] == VertexType::FREE) {
            neighbours[neighbourCount++] = Neighbour{
                .id = id - m_Width,
                .distance = 1,
            };
        }

        if (vertex.x + 1 < m_Width
            && m_Vertices[id + 1] == VertexType::FREE) {
            neighbours[neighbourCount++] = Neighbour{
                .id = id + 1,
                .distance = 1,
            };
        }

        if (vertex.y + 1 < m_Height
            && m_Vertices[id + m_Width] == VertexType::FREE) {
            neighbours[neighbourCount++] = Neighbour{
                .id = id + m_Width,
                .distance = 1,
            };
        }

        return neighbourCount;
    }

    [[nodiscard]] static size_t heuristic(const Vertex from, const Vertex to) {
        return (from.x < to.x ? to.x - from.x : from.x - to.x)
               + (from.y < to.y ? to.y - from.y : from.y - to.y);
    }

private:
    enum class VertexType : uint8_t {
        FREE = 0,
        OCCUPIED,
    };

private:
    size_t m_Width, m_Height;
    std::vector<VertexType> m_Vertices;
};

}