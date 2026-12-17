#pragma once

#include "Agent.hpp"
#include "GridGraph.hpp"

#include <vector>

namespace mapf {

struct AgentsState {
    std::vector<Vertex> positions;
    std::vector<Vertex> goals;
    std::vector<AgentPriority> priorities;

    [[nodiscard]] size_t throughput() const;
};

}