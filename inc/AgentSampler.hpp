#pragma once

#include "Agent.hpp"

#include <random>

namespace mapf {

class AgentSampler {
public:
    explicit AgentSampler(
        std::size_t agentCount,
        std::mt19937_64::result_type seed = std::random_device{}()) noexcept;

    [[nodiscard]] std::vector<Agent> pick(std::size_t agentCount);

private:
    void shuffleFirstNAgents(std::size_t n);

private:
    std::mt19937 m_Generator;

    std::vector<Agent> m_Agents;
};

}