#include "AgentsState.hpp"

#include "Assert.hpp"

namespace mapf {

size_t AgentsState::throughput() const {
    MAPF_ASSERT(positions.size() == goals.size());

    size_t throughput = 0;
    for (Agent a = 0; a < positions.size(); ++a) {
        throughput += positions[a] == goals[a];
    }

    return throughput;
}

}