#include "../inc/GridGraph.hpp"

#include "../inc/Assert.hpp"

mapf::GridGraph::GridGraph(std::istream& graphStream)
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

    MAPF_ASSERT(m_Vertices.size() == m_Width * m_Height);
}