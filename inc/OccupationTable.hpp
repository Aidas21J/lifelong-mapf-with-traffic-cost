#pragma once
#include "Agent.hpp"
#include "GridGraph.hpp"

#include <optional>


namespace mapf {

class OccupationTable {
public:
    OccupationTable() = delete;

    explicit OccupationTable(size_t vertexCount);

    [[nodiscard]] bool occupiedNow(Vertex vertex) const;

    [[nodiscard]] bool occupiedNext(Vertex vertex) const;

    void occupyNow(Vertex vertex, Agent agent);

    void occupyNext(Vertex vertex, Agent agent);

    void freeNow(Vertex vertex);

    void freeNext(Vertex vertex);

    [[nodiscard]] bool noOccupiedNow() const;

    [[nodiscard]] bool noOccupiedNext() const;

    [[nodiscard]] std::optional<Agent> agentNowOccupying(Vertex vertex) const;

    [[nodiscard]] std::optional<Agent> agentNextOccupying(Vertex vertex) const;

private:
    static constexpr Agent NO_AGENT = std::numeric_limits<Agent>::max();

    std::vector<Agent> m_OccupiedNow;
    std::vector<Agent> m_OccupiedNext;
};

}