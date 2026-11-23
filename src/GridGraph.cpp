#include "GridGraph.hpp"

#include <cassert>

#define ASSERT(expr, ...) assert(expr)

mapf::GridGraph::GridGraph(std::istream& graphStream)
    : m_Width(0),
      m_Height(0),
      m_Vertices(std::vector<VertexType>()) {
    std::string keyword;

    graphStream >> keyword;
    ASSERT(keyword == "type");
    graphStream >> keyword;
    ASSERT(keyword == "octile");

    graphStream >> keyword;
    ASSERT(keyword == "height");
    graphStream >> m_Height;

    graphStream >> keyword;
    ASSERT(keyword == "width");
    graphStream >> m_Width;

    graphStream >> keyword;
    ASSERT(keyword == "map");

    m_Vertices.reserve(m_Width * m_Height);
    std::string line;
    while (std::getline(graphStream, line)) {
        if (line.empty()) {
            continue;
        }
        ASSERT(line.length() == m_Width);

        for (const auto& vertexChar : line) {
            switch (vertexChar) {
            case '.':
            case 'G':
            case 'S':
                m_Vertices.emplace_back(VertexType::FREE);
                break;
            case '@':
            case 'O':
            case 'T':
            case 'W':
                m_Vertices.emplace_back(VertexType::OCCUPIED);
                break;
            default:
                ASSERT(false);
            }
        }
    }

    ASSERT(m_Vertices.size() == m_Width * m_Height);
}