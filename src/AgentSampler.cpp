#include "AgentSampler.hpp"

#include "Assert.hpp"

#include <span>

namespace mapf {

AgentSampler::AgentSampler(const std::size_t agentCount,
                           const std::mt19937_64::result_type seed) noexcept
    : m_Generator(seed),
      m_Agents(agentCount) {
    std::iota(m_Agents.begin(), m_Agents.end(), 0);
}


std::vector<Agent> AgentSampler::pick(const std::size_t agentCount) {
    MAPF_ASSERT(agentCount <= m_Agents.size());
    shuffleFirstNAgents(agentCount);
    const auto picked = std::span(m_Agents).first(agentCount);
    return {picked.begin(), picked.end()};
}


void AgentSampler::shuffleFirstNAgents(const std::size_t n) {
    MAPF_ASSERT(n <= m_Agents.size());
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t swapOffset = m_Generator() % (m_Agents.size() - i);
        std::swap(m_Agents[i], m_Agents[i + swapOffset]);
    }
}

}