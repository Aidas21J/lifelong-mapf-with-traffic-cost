cmake_minimum_required(VERSION 4.3)
project(lifelong_mapf_with_traffic_cost)

set(CMAKE_CXX_STANDARD 20)

add_executable(lifelong_mapf_with_traffic_cost main.cpp
        src/GridGraph.cpp
        src/AStarSolver.cpp
        src/PIBTSolver.cpp
        src/DistanceTable.cpp
        src/OccupationTable.cpp
        src/FlowCounts.cpp
        src/VertexAssigner.cpp
        src/AgentsState.cpp
        src/Stats.cpp
        src/AgentSampler.cpp
        src/GuideHeuristic.cpp
        src/GuidePlanner.cpp
        src/ReservationTable.cpp
        src/SpaceTimeAStar.cpp
        src/WHCASolver.cpp
        src/Options.cpp
)

target_include_directories(lifelong_mapf_with_traffic_cost PRIVATE inc)