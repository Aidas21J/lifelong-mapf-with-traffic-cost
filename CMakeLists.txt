cmake_minimum_required(VERSION 4.3)
project(lifelong_mapf_with_traffic_cost)

set(CMAKE_CXX_STANDARD 20)

add_executable(lifelong_mapf_with_traffic_cost main.cpp
        src/GridGraph.cpp
        src/GridGraph.hpp
        src/Assert.hpp
)
