#pragma once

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